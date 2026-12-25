"""Head expression screen card contracts against fakes; never touches the screen."""
import base64
import importlib.util
import json
import os
import tempfile
import threading
import time
import unittest
import urllib.error
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest.mock import Mock, call, patch

import face
from face import BUILTIN, FacePlugin, NOT_SHOWABLE, SHOWABLE, inspect_mp4
from native_backend import NativeBackend

SERVICE = 'rosanext.expression.grpc.Expresser'
TOKEN = 'a1' * 32
# What a user pastes into the settings; nothing of it may come back out of the card.
PASTED_KEY = '-----BEGIN OPENSSH PRIVATE KEY----- b3BlbnNz -----END OPENSSH PRIVATE KEY-----'
UPLOAD_DIR = tempfile.mkdtemp()
# What estop.latest returns on this robot when all is well, as read on
# 2026-12-25: the arms never report, so the aggregate flags are None while
# four sources can be read. The system source tells of e-stops only: it has
# no fault to tell.
CLEAR = {'estop': None, 'fault': None, 'available': False, 'any_source_available': True,
         'sources': {'system': {'available': True, 'estop': False, 'fault': None},
                     'chassis': {'available': True, 'estop': False, 'fault': False},
                     'joint:joint-torso-lift': {'available': True, 'estop': False, 'fault': False},
                     'left_arm': {'available': False, 'estop': None, 'fault': None,
                                  'reason': 'no_verified_arm_safety_source'},
                     'right_arm': {'available': False, 'estop': None, 'fault': None,
                                   'reason': 'no_verified_arm_safety_source'}}}


def source(**flags):
    return {'estop': None, 'fault': None, 'available': False, 'sources': {'system': {'available': True, **flags}}}


def box(kind, payload):
    return (len(payload) + 8).to_bytes(4, 'big') + kind + payload


def mp4(width=480, height=480, timescale=30, frames=120, codec=b'avc1', tracks=1):
    sample = box(codec, bytes(8) + bytes(16) + width.to_bytes(2, 'big') + height.to_bytes(2, 'big') + bytes(20))
    stsd = box(b'stsd', bytes(4) + b'\x00\x00\x00\x01' + sample)
    stbl = box(b'stbl', stsd)
    minf = box(b'minf', stbl)
    mdhd = box(b'mdhd', bytes(12) + timescale.to_bytes(4, 'big') + frames.to_bytes(4, 'big'))
    trak = box(b'trak', box(b'mdia', mdhd + minf))
    return box(b'ftyp', b'isom' + bytes(4)) + box(b'moov', trak * tracks) + box(b'mdat', bytes(16))


def worker(safety=None):
    result, calls = Mock(), []

    def call(method, **params):
        calls.append((method, params))
        if method == 'face.status':
            return {'expressing': 'idle'}
        if method == 'estop.latest':
            if isinstance(safety, Exception):
                raise safety
            return CLEAR if safety is None else safety
        return {'accepted': True}
    result.call.side_effect = call
    result.calls = calls
    return result


class FakeHelper(BaseHTTPRequestHandler):
    replies = {}
    seen = []

    def log_message(self, *args):
        pass

    def answer(self, status, payload):
        body = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def handle_one(self):
        length = int(self.headers.get('Content-Length', '0'))
        body = self.rfile.read(length) if length else b''
        self.seen.append((self.command, self.path, self.headers.get('Authorization'), body))
        if self.headers.get('Authorization') != 'Bearer ' + TOKEN:
            return self.answer(401, {'ok': False, 'error': 'unauthorized'})
        outcome = self.replies.get((self.command, self.path), (200, {'ok': True, 'name': 'x'}))
        self.answer(*outcome)

    do_PUT = handle_one
    do_DELETE = handle_one
    do_GET = handle_one


class FaceCase(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.registry = os.path.join(self.folder.name, 'face', 'custom.json')
        os.makedirs(os.path.dirname(self.registry))
        self.token = os.path.join(self.folder.name, 'face-helper.token')
        with open(self.token, 'w') as handle:
            handle.write(TOKEN + '\n')
        FakeHelper.seen = []
        FakeHelper.replies = {}
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), FakeHelper)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        # No test may reach the motion board: setting the helper up from the
        # driver is refused, with a stable reason, unless a test says otherwise.
        self.patches = [patch.object(face, 'REGISTRY_FILE', self.registry), patch.object(face, 'TOKEN_FILE', self.token),
                        patch.object(face, 'UPLOAD_DIR', UPLOAD_DIR), patch.object(face, '_token_from_driver', None),
                        patch.object(face, '_helper_state', 'not_set_up'), patch.object(face, '_failed_at', None),
                        patch.object(face, '_forgotten', 0),
                        patch.object(face, 'setup_helper', side_effect=face.HelperSetupError('not_set_up_in_tests')),
                        patch.object(face, 'store_key', side_effect=face.HelperSetupError('not_kept_in_tests')),
                        patch.object(face, 'key_source', return_value='none'),
                        patch.object(face, 'HELPER_URL', 'http://127.0.0.1:%d' % self.server.server_address[1])]
        for item in self.patches:
            item.start()
            self.addCleanup(item.stop)
        self.addCleanup(self.server.shutdown)
        self.addCleanup(self.folder.cleanup)

    def card(self, config=None, safety=None):
        return FacePlugin({'registry_file': self.registry, **(config or {})}, worker(safety))

    def uploaded(self, data):
        path = os.path.join(UPLOAD_DIR, 'clip.mp4')
        with open(path, 'wb') as handle:
            handle.write(data)
        return path

    def settled(self, card):
        """Wait for the background set-up of the helper to end; True when it ended."""
        deadline = time.monotonic() + 5
        while face.helper_stand() == 'setting_up' and time.monotonic() < deadline:
            time.sleep(0.01)
        return face.helper_stand() != 'setting_up'


class Mp4InspectionTests(unittest.TestCase):
    def test_accepts_a_square_h264_clip_and_reports_its_shape(self):
        details = inspect_mp4(mp4())
        self.assertEqual((480, 480, 4.0), (details['width'], details['height'], details['duration_s']))
        self.assertEqual(848, inspect_mp4(mp4(width=848, height=848))['width'])

    def test_rejects_files_that_are_not_a_single_short_square_h264_track(self):
        cases = {'not_mp4': b'RIFF' + bytes(64), 'no_moov': box(b'ftyp', b'isom'),
                 'wide': mp4(width=640, height=480), 'tiny': mp4(width=8, height=8), 'huge': mp4(width=1024, height=1024),
                 'long': mp4(frames=301), 'empty_track': mp4(frames=0), 'other_codec': mp4(codec=b'hev1'),
                 'two_video_tracks': mp4(tracks=2), 'truncated': mp4()[:-40]}
        for label, data in cases.items():
            with self.subTest(label=label), self.assertRaises(ValueError):
                inspect_mp4(data)
        short_header = mp4()
        position = short_header.index(b'mdhd') + 4
        with self.assertRaisesRegex(ValueError, 'face_file_not_mp4'):
            inspect_mp4(short_header[:position] + b'\x01' + short_header[position + 1:])
        with self.assertRaisesRegex(ValueError, 'face_file_size_invalid'):
            inspect_mp4(b'')

    def test_an_empty_mdhd_box_is_rejected_instead_of_reading_the_next_box(self):
        sample = box(b'avc1', bytes(8) + bytes(16) + (480).to_bytes(2, 'big') + (480).to_bytes(2, 'big') + bytes(20))
        stsd = box(b'stsd', bytes(4) + b'\x00\x00\x00\x01' + sample)
        minf = box(b'minf', box(b'stbl', stsd))
        mdia = box(b'mdia', box(b'mdhd', b'') + minf)
        data = box(b'ftyp', b'isom' + bytes(4)) + box(b'moov', box(b'trak', mdia)) + box(b'mdat', bytes(16))
        with self.assertRaisesRegex(ValueError, 'face_file_not_mp4'):
            inspect_mp4(data)


class FaceCardTests(FaceCase):
    def test_list_info_and_start_report_vendor_configured_and_uploaded_expressions(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_uploaded'], handle)
        card = self.card({'custom': ['zz_configured']})
        info = card.dispatch('info', {})
        self.assertEqual(('idle', list(SHOWABLE) + ['zz_configured', 'zz_uploaded']),
                         (info['state'], [item['name'] for item in info['expressions']]))
        listing = card.dispatch('list', {})['expressions']
        self.assertEqual(1, len(card.worker.calls), 'list reads no hardware')
        self.assertEqual(list(SHOWABLE) + ['zz_configured', 'zz_uploaded'], [item['name'] for item in listing])
        self.assertEqual({'name': 'default', 'meaning': 'standby', 'source': 'vendor'},
                         next(item for item in listing if item['name'] == 'default'))
        self.assertEqual(['config', 'uploaded'], [item['source'] for item in listing[-2:]])
        self.assertEqual(('ready', 'idle'), (card.dispatch('start', {})['state'], card.dispatch('start', {})['expressing']))
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        self.assertEqual('unknown_action', card.dispatch('wave', {})['error'])
        with open(self.registry, 'w') as handle:
            handle.write('{"not": "a list"}')
        # info and list answer in the same shape, so one can feed the other.
        info = self.card({'custom': ['zz_configured']}).dispatch('info', {})
        self.assertEqual(info['expressions'], self.card({'custom': ['zz_configured']}).dispatch('list', {})['expressions'])
        self.assertEqual(list(SHOWABLE) + ['zz_configured'], [item['name'] for item in info['expressions']])
        with open(self.registry, 'w') as handle:
            json.dump(['zz_uploaded', 'red'], handle)
        # A vendor animation is never listed as an upload, whatever the file says.
        self.assertEqual(['zz_uploaded'], self.card().registered())
        self.assertEqual(1, [item['name'] for item in self.card().dispatch('list', {})['expressions']].count('red'))

    def test_every_vendor_animation_except_the_safety_screens_can_be_shown_by_its_english_name(self):
        self.assertEqual(set(BUILTIN), set(face.MEANING), 'every vendor animation has an English meaning')
        self.assertEqual(('e_stop', 'fault'), NOT_SHOWABLE)
        remote = worker()
        card = FacePlugin({'registry_file': self.registry}, remote)
        for expression in SHOWABLE:
            with self.subTest(expression=expression):
                self.assertEqual(('completed', expression), (lambda r: (r['state'], r['expression']))(card.dispatch('show', {'expression': expression})))
        self.assertEqual([('face.express', {'expression': name}) for name in SHOWABLE],
                         [call for call in remote.calls if call[0] == 'face.express'])
        # The head screen must not show an emergency stop or a fault the robot is not in.
        shown = len(remote.calls)
        for expression in NOT_SHOWABLE:
            with self.subTest(expression=expression):
                result = card.dispatch('show', {'expression': expression})
                self.assertEqual(('error', 'expression_not_showable:急停和故障画面由原厂自动切换，不能手动显示'),
                                 (result['state'], result['error']))
        self.assertEqual(shown, len(remote.calls))

    def test_show_rejects_names_outside_the_list_before_any_io(self):
        for expression in ('zz_unknown', 'task_normal.mp4', '', None, 3, ['default'], 'Default', 'red '):
            with self.subTest(expression=expression):
                remote = worker()
                result = self.card().dispatch('show', {'expression': expression})
                self.assertEqual(('error', 'expression_not_allowed:用 list 查询可以显示的名称'), (result['state'], result['error']))
                remote.call.assert_not_called()

    def test_show_refuses_while_an_estop_or_fault_screen_may_be_showing(self):
        for safety in (source(estop=True), source(fault=True), {'estop': True, 'fault': False}):
            remote = worker(safety)
            result = FacePlugin({'registry_file': self.registry}, remote).dispatch('show', {'expression': 'task_normal'})
            self.assertEqual(('error', 'face_safety_expression_active'), (result['state'], result['error']))
            self.assertEqual(['estop.latest'], [method for method, _ in remote.calls])

    def test_show_refuses_when_no_safety_source_can_be_read(self):
        # The steady state of this robot: the aggregate flags are None because
        # the arms never report.  With no readable source at all the card must
        # not guess that the screen is free.
        for safety in ({'estop': None, 'fault': None}, {'sources': {}}, 'idle',
                       {'sources': {'left_arm': {'available': False, 'estop': None, 'fault': None}}}):
            with self.subTest(safety=safety):
                remote = worker(safety)
                result = FacePlugin({'registry_file': self.registry}, remote).dispatch('show', {'expression': 'task_normal'})
                self.assertEqual(('error', 'face_safety_status_unknown'), (result['state'], result['error']))
                self.assertEqual(['estop.latest'], [method for method, _ in remote.calls])
        remote = worker(TimeoutError('safety status unavailable'))
        card = FacePlugin({'registry_file': self.registry}, remote)
        self.assertEqual('error', card.dispatch('show', {'expression': 'default'})['state'])
        self.assertEqual(['estop.latest'], [method for method, _ in remote.calls])
        self.assertEqual('completed', self.card().dispatch('show', {'expression': 'default'})['state'])

    def test_show_refuses_when_a_source_that_can_usually_be_read_cannot_be_read_now(self):
        # The chassis stops answering while the system source still answers: whether the chassis is in e-stop or in
        # fault is not known, so the screen is left alone. Only a source for which this robot has nothing to read,
        # the arms, may be missing.
        path = self.uploaded(mp4())
        for number, name in enumerate(('system', 'chassis', 'joint:joint-torso-lift')):
            with self.subTest(source=name):
                stale = json.loads(json.dumps(CLEAR))
                stale['sources'][name] = {'available': False, 'estop': None, 'fault': None,
                                          'reason': 'feedback_unavailable_or_stale'}
                card = self.card(safety=stale)
                result = card.dispatch('show', {'expression': 'task_normal'})
                self.assertEqual(('error', 'face_safety_status_unknown'), (result['state'], result['error']))
                # An upload still puts the file on the screen; only the switching is left out.
                result = card.dispatch('upload', {'file': path, 'name': 'zz_stale_%d' % number})
                self.assertEqual(('completed', False, 'face_not_shown:face_safety_status_unknown'),
                                 (result['state'], result['shown'], result['warning']))
                self.assertEqual([], [method for method, _ in card.worker.calls if method == 'face.express'])

    def test_a_source_that_can_be_read_but_does_not_say_whether_there_is_an_estop_leaves_it_unknown(self):
        unknown = source()
        unknown['sources']['system']['estop'] = None
        result = FacePlugin({'registry_file': self.registry}, worker(unknown)).dispatch('show', {'expression': 'task_normal'})
        self.assertEqual(('error', 'face_safety_status_unknown'), (result['state'], result['error']))

    def test_the_screen_is_changed_while_every_source_this_robot_has_can_be_read_and_says_clear(self):
        # The state of this robot when all is well: the system source has no fault to tell, and the arms have no
        # source at all.
        for action, arguments in (('show', {'expression': 'task_normal'}), ('upload', {'file': self.uploaded(mp4()),
                                                                                     'name': 'zz_clear'})):
            with self.subTest(action=action):
                self.assertEqual('completed', self.card().dispatch(action, arguments)['state'])

    def test_upload_checks_the_file_then_sends_it_to_the_helper_and_registers_it(self):
        path = self.uploaded(mp4())
        card = self.card()
        result = card.dispatch('upload', {'file': path, 'name': 'zz_demo'})
        self.assertEqual(('completed', 'zz_demo', 480), (result['state'], result['expression'], result['width']))
        method, target, authorization, body = FakeHelper.seen[0]
        self.assertEqual(('PUT', '/face/files/zz_demo', 'Bearer ' + TOKEN), (method, target, authorization))
        self.assertEqual(mp4(), body)
        self.assertEqual(['zz_demo'], card.registered())
        self.assertTrue(result['shown'])
        self.assertEqual(('face.express', {'expression': 'zz_demo'}), card.worker.calls[-1])
        self.assertIn('zz_demo', [item['name'] for item in card.dispatch('info', {})['expressions']])

    def test_upload_rejects_bad_names_files_and_clips_without_calling_the_helper(self):
        card, path = self.card(), self.uploaded(mp4())
        cases = [({'file': path, 'name': 'e_stop'}, 'face_name_already_used'), ({'file': path, 'name': 'a-b'}, 'face_name_invalid'),
                 ({'file': path, 'name': 'default'}, 'face_name_already_used'),
                 ({'file': '/etc/passwd', 'name': 'zz_x'}, 'face_file_path_invalid'),
                 ({'file': path + '.missing', 'name': 'zz_x'}, 'face_file_unreadable')]
        for args, message in cases:
            with self.subTest(args=args):
                self.assertTrue(card.dispatch('upload', args)['error'].startswith(message))
        for label, data in {'not_mp4': b'RIFF' + bytes(64), 'wide': mp4(width=640, height=480), 'long': mp4(frames=301)}.items():
            with self.subTest(label=label):
                self.assertEqual('error', card.dispatch('upload', {'file': self.uploaded(data), 'name': 'zz_x'})['state'])
        self.assertEqual([], FakeHelper.seen)
        self.assertEqual([], card.registered())

    def test_upload_reports_helper_failures_and_keeps_the_list_unchanged(self):
        path = self.uploaded(mp4())
        for outcome, message in (((409, {'ok': False, 'error': 'reserved_name'}), 'face_helper_rejected:reserved_name'),
                                 ((502, {'ok': False, 'error': 'screen_verify_failed'}), 'face_helper_rejected:screen_verify_failed'),
                                 ((200, {'ok': False}), 'face_helper_rejected:None')):
            with self.subTest(outcome=outcome):
                FakeHelper.replies = {('PUT', '/face/files/zz_x'): outcome}
                card = self.card()
                result = card.dispatch('upload', {'file': path, 'name': 'zz_x'})
                self.assertEqual(('error', message), (result['state'], result['error']))
                self.assertEqual([], card.registered())

    def test_delete_removes_only_registered_expressions(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_old', 'zz_gone'], handle)
        card = self.card({'custom': ['zz_configured']})
        for expression in ('default', 'boot', 'zz_configured', 'zz_unknown', None):
            with self.subTest(expression=expression):
                self.assertEqual('face_expression_not_deletable', card.dispatch('delete', {'target': expression})['error'])
        self.assertEqual([], FakeHelper.seen)
        result = card.dispatch('delete', {'target': 'zz_gone'})
        self.assertEqual(('completed', 'zz_gone'), (result['state'], result['deleted']))
        self.assertEqual(('DELETE', '/face/files/zz_gone', 'Bearer ' + TOKEN, b''), FakeHelper.seen[0])
        self.assertEqual(['zz_old'], card.registered())
        self.assertEqual(('face.express', {'expression': 'default'}), card.worker.calls[-1])

    def test_delete_keeps_a_vendor_safety_screen_and_still_updates_the_list(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_gone'], handle)
        card = self.card(safety=source(estop=True))
        result = card.dispatch('delete', {'target': 'zz_gone'})
        self.assertEqual('completed', result['state'])
        self.assertEqual([], card.registered())
        self.assertNotIn('face.express', [method for method, _ in card.worker.calls])

    def test_a_name_the_helper_no_longer_knows_is_forgotten_only_when_the_file_is_gone(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_gone', 'zz_stranded'], handle)
        FakeHelper.replies = {('DELETE', '/face/files/zz_gone'): (409, {'ok': False, 'error': 'not_installed_by_helper'}),
                              ('DELETE', '/face/files/zz_stranded'): (409, {'ok': False, 'error': 'not_installed_by_helper'}),
                              ('GET', '/face/files'): (200, {'ok': True, 'files': ['default', 'zz_stranded'], 'installed': []})}
        card = self.card()
        result = card.dispatch('delete', {'target': 'zz_stranded'})
        self.assertEqual(('error', 'face_file_on_screen_but_not_tracked_by_helper'), (result['state'], result['error']))
        result = card.dispatch('delete', {'target': 'zz_gone'})
        self.assertEqual(('completed', 'zz_gone', 'file_was_already_off_the_screen'),
                         (result['state'], result['deleted'], result['note']))
        self.assertEqual(['zz_stranded'], card.registered())
        # A listing that did not come back as a list of files proves nothing:
        # the entry stays.
        for listing in ((200, b'not json'), (200, {'ok': True, 'files': 'default'}), (200, {'files': ['zz_stranded']})):
            with self.subTest(listing=listing):
                FakeHelper.replies = {('DELETE', '/face/files/zz_stranded'): (409, {'ok': False, 'error': 'not_installed_by_helper'}),
                                      ('GET', '/face/files'): listing}
                result = self.card().dispatch('delete', {'target': 'zz_stranded'})
                self.assertEqual(('error', 'face_screen_listing_unavailable'), (result['state'], result['error']))
                self.assertEqual(['zz_stranded'], self.card().registered())

    def test_a_delete_whose_list_update_fails_can_be_repeated(self):
        # The file is already off the screen; refusing the retry forever would
        # leave an entry that advertises a file that does not exist.
        with open(self.registry, 'w') as handle:
            json.dump(['zz_gone'], handle)
        card = self.card()
        with patch.object(FacePlugin, '_write', side_effect=OSError('disk full')):
            result = card.dispatch('delete', {'target': 'zz_gone'})
        self.assertEqual(('error', 'face_registry_write_failed:file_removed'), (result['state'], result['error']))
        self.assertEqual(['zz_gone'], card.registered())
        FakeHelper.replies = {('DELETE', '/face/files/zz_gone'): (409, {'ok': False, 'error': 'not_installed_by_helper'}),
                              ('GET', '/face/files'): (200, {'ok': True, 'files': ['default'], 'installed': []})}
        self.assertEqual('completed', card.dispatch('delete', {'target': 'zz_gone'})['state'])
        self.assertEqual([], card.registered())

    def test_helper_errors_are_reported_without_a_stack_trace(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        card = self.card()
        FakeHelper.replies = {('DELETE', '/face/files/zz_x'): (503, {'ok': False, 'error': 'screen_unavailable'})}
        self.assertEqual('face_helper_rejected:screen_unavailable', card.dispatch('delete', {'target': 'zz_x'})['error'])
        self.assertEqual(['zz_x'], card.registered())
        with open(self.token, 'w') as handle:
            handle.write('short')
        self.assertIn('face_helper_token_invalid', card.dispatch('delete', {'target': 'zz_x'})['error'])
        os.remove(self.token)
        # With no token file, the helper is set up from the driver in the
        # background: a call that finds it not set up is refused, to be made again.
        with patch.object(face, 'setup_helper', side_effect=face.HelperSetupError('driver_key_not_authorized')) as set_up:
            self.assertEqual('face_helper_not_set_up:setting_up', card.dispatch('delete', {'target': 'zz_x'})['error'])
            self.assertTrue(self.settled(card))
            # From then on, what became of the set-up is told.
            self.assertEqual('face_helper_not_set_up:driver_key_not_authorized', card.dispatch('delete', {'target': 'zz_x'})['error'])
        # A moment has passed since the set-up failed, so another may be started now.
        face._failed_at = None
        FakeHelper.replies = {}
        with patch.object(face, 'setup_helper', return_value=TOKEN) as set_up:
            self.assertEqual('face_helper_not_set_up:driver_key_not_authorized', card.dispatch('delete', {'target': 'zz_x'})['error'])
            self.assertTrue(self.settled(card))
            self.assertEqual('completed', card.dispatch('delete', {'target': 'zz_x'})['state'])
        self.assertEqual((1, face.HELPER_PROGRAM), (set_up.call_count, set_up.call_args.args[0]))
        self.assertEqual(('DELETE', '/face/files/zz_x', 'Bearer ' + TOKEN, b''), FakeHelper.seen[-1])
        self.assertEqual([], card.registered())
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        with open(self.token, 'w') as handle:
            handle.write(TOKEN)
        real_open = open

        def deny_token(file, *args, **kwargs):
            if file == self.token:
                raise PermissionError(13, 'Permission denied')
            return real_open(file, *args, **kwargs)
        # A token the driver cannot read is a stable code, not a Python message.
        with patch('builtins.open', side_effect=deny_token):
            self.assertEqual('face_helper_token_unreadable', card.dispatch('delete', {'target': 'zz_x'})['error'])

class HelperSetUpTests(FaceCase):
    """The helper is set up on the motion board from the driver, for a host with no token file."""

    def test_a_token_file_on_the_host_is_used_and_the_driver_sets_nothing_up(self):
        card = self.card()
        with patch.object(face, 'setup_helper') as set_up:
            self.assertEqual(('ready', 'ready', 'ready'), (card.dispatch('start', {})['helper'], card.dispatch('info', {})['helper'],
                                                          self.settled(card) and card.dispatch('info', {})['helper']))
        self.assertEqual([], set_up.call_args_list)

    def test_start_sets_the_helper_up_in_the_background_and_info_tells_how_it_stands(self):
        os.remove(self.token)
        card = self.card()
        # The set-up is held back, so that the card is seen while it waits for it.
        release = threading.Event()

        def set_up(program):
            release.wait(5)
            return TOKEN
        with patch.object(face, 'setup_helper', side_effect=set_up) as set_up:
            started = card.dispatch('start', {})
            # Neither start nor info waits for the motion board.
            self.assertEqual(('ready', 'setting_up', 'setting_up'), (started['state'], started['helper'], card.dispatch('info', {})['helper']))
            release.set()
            self.assertTrue(self.settled(card))
            self.assertEqual('ready', card.dispatch('info', {})['helper'])
            # Once set up, the token is kept: later calls do not go to the board again.
            self.assertEqual(('ready', 'ready'), (card.dispatch('start', {})['helper'], card.dispatch('info', {})['helper']))
            self.assertEqual(1, set_up.call_count)

    def test_a_set_up_that_fails_is_reported_with_its_reason_and_tried_again_later(self):
        os.remove(self.token)
        card = self.card()
        with patch.object(face, 'setup_helper', side_effect=[face.HelperSetupError('board_unreachable'), TOKEN]) as set_up:
            card.dispatch('start', {})
            self.assertTrue(self.settled(card))
            # info tells why, and does not try again by itself.
            self.assertEqual(('not_set_up:board_unreachable', 1), (card.dispatch('info', {})['helper'], set_up.call_count))
            # A moment has passed since the set-up failed, so the start of the card may try again.
            face._failed_at = None
            card.dispatch('start', {})
            self.assertTrue(self.settled(card))
            self.assertEqual(('ready', 2), (card.dispatch('info', {})['helper'], set_up.call_count))

    def test_a_set_up_that_fails_in_a_way_the_driver_has_no_reason_for_does_not_leave_the_card_waiting_forever(self):
        os.remove(self.token)
        card = self.card()
        with patch.object(face, 'setup_helper', side_effect=KeyError('pid')) as broken:
            card.dispatch('start', {})
            self.assertTrue(self.settled(card))
            # Not "setting up" any more: what raised is told, and a later start tries again.
            self.assertEqual('not_set_up:setup_failed:KeyError', card.dispatch('info', {})['helper'])
            with open(self.registry, 'w') as handle:
                json.dump(['zz_x'], handle)
            self.assertEqual('face_helper_not_set_up:setup_failed:KeyError',
                             card.dispatch('delete', {'target': 'zz_x'})['error'])
            self.assertEqual(['zz_x'], card.registered())
            self.assertTrue(self.settled(card))
        # Once, when the card started: the delete that needed the helper did not start another at once.
        self.assertEqual(1, broken.call_count)
        face._failed_at = None
        with patch.object(face, 'setup_helper', return_value=TOKEN) as set_up:
            card.dispatch('start', {})
            self.assertTrue(self.settled(card))
            self.assertEqual('ready', card.dispatch('info', {})['helper'])
        self.assertEqual(1, set_up.call_count)

    def test_when_the_helper_no_longer_goes_by_the_token_the_driver_brings_back_the_one_it_goes_by_now(self):
        # The helper's token was made anew on the board, or it is another helper now: it is there, and it refuses the token.
        os.remove(self.token)
        path = self.uploaded(mp4())
        card = self.card()
        with patch.object(face, '_token_from_driver', '0' * 64), patch.object(face, 'setup_helper', return_value=TOKEN) as set_up:
            first = card.dispatch('upload', {'file': path, 'name': 'zz_new'})
            # Refused as not set up, to be made again: the old token is dropped and the helper set up again, which brings back its token.
            self.assertEqual(('error', 'face_helper_not_set_up:setting_up'), (first['state'], first['error']))
            self.assertEqual([], card.registered())
            self.assertTrue(self.settled(card))
            self.assertEqual(1, set_up.call_count)
            self.assertEqual('completed', card.dispatch('upload', {'file': path, 'name': 'zz_new'})['state'])
        self.assertEqual(('Bearer ' + TOKEN, ['zz_new']), (FakeHelper.seen[-1][2], card.registered()))

    def test_a_token_file_on_the_host_is_not_dropped_when_the_helper_refuses_it(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        with open(self.token, 'w') as handle:
            handle.write('f' * 64)
        card = self.card()
        with patch.object(face, 'setup_helper') as set_up:
            self.assertEqual('face_helper_rejected:unauthorized', card.dispatch('delete', {'target': 'zz_x'})['error'])
        self.assertEqual([], set_up.call_args_list)
        self.assertEqual(['zz_x'], card.registered())

    def test_a_set_up_that_failed_is_not_started_again_at_once_by_every_call(self):
        # Calls made again and again must not set the driver logging in on the board again and again.
        os.remove(self.token)
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        card = self.card()
        with patch.object(face, 'setup_helper', side_effect=face.HelperSetupError('board_unreachable')) as set_up:
            card.dispatch('start', {})
            self.assertTrue(self.settled(card))
            for _ in range(3):
                self.assertEqual('face_helper_not_set_up:board_unreachable', card.dispatch('delete', {'target': 'zz_x'})['error'])
            self.assertEqual((1, ['zz_x']), (set_up.call_count, card.registered()))
            # Once the moment has passed, the next call sets it up again.
            face._failed_at = None
            card.dispatch('delete', {'target': 'zz_x'})
            self.assertTrue(self.settled(card))
            self.assertEqual(2, set_up.call_count)

    def test_another_key_saved_in_the_settings_is_tried_at_once_though_a_set_up_just_failed(self):
        os.remove(self.token)
        card = self.card()
        with patch.object(face, 'setup_helper', side_effect=[face.HelperSetupError('driver_key_not_authorized'), TOKEN]) as set_up, \
                patch.object(face, 'store_key', return_value=True):
            card.dispatch('start', {})
            self.assertTrue(self.settled(card))
            self.assertEqual('not_set_up:driver_key_not_authorized', card.dispatch('info', {})['helper'])
            saved = card.dispatch('config', {'board_key': PASTED_KEY})
            self.assertTrue(self.settled(card))
            self.assertEqual(('completed', 'ready', 2), (saved['state'], card.dispatch('info', {})['helper'], set_up.call_count))

    def test_a_call_that_forgets_the_helper_does_not_wait_for_a_set_up_that_is_going_on(self):
        # Another key is saved while the helper is being set up. Setting the helper up means logins on the
        # motion board, which can take longer than a call may last: saving the key must not wait for them.
        os.remove(self.token)
        card = self.card()
        entered, release, holds = threading.Event(), threading.Event(), []

        def set_up(program):
            holds.append(program)
            if len(holds) == 1:
                # The set-up with the key there was before takes as long as the test holds it.
                entered.set()
                release.wait(5)
            return TOKEN

        with patch.object(face, 'setup_helper', side_effect=set_up), patch.object(face, 'store_key', return_value=True):
            card.dispatch('start', {})
            self.assertTrue(entered.wait(5))
            with ThreadPoolExecutor(max_workers=1) as pool:
                saved = pool.submit(card.dispatch, 'config', {'board_key': PASTED_KEY}).result(timeout=5)
            # Answered while the set-up is still going on.
            self.assertEqual(('completed', 'setting_up', 1), (saved['state'], saved['helper'], len(holds)))
            release.set()
            self.assertTrue(self.settled(card))
        # What the first set-up brought back was had with the key there was before: it is not kept, and the
        # helper is set up again with the saved key.
        self.assertEqual((2, 'ready'), (len(holds), card.dispatch('info', {})['helper']))

    def test_a_call_is_never_refused_as_not_set_up_with_ready_as_the_reason(self):
        # A set-up may end between the helper being looked for and the call being refused: that is no reason to tell.
        with patch.object(face, 'helper_stand', return_value='ready'), patch.object(face, 'setup_helper') as set_up:
            self.assertEqual('face_helper_not_set_up:setting_up', str(face.not_set_up()))
        self.assertEqual([], set_up.call_args_list)

    def test_start_and_info_answer_an_error_when_no_set_up_thread_can_be_started(self):
        os.remove(self.token)
        card = self.card()
        with patch.object(face, 'see_to_helper', side_effect=RuntimeError("can't start new thread")):
            for action in ('start', 'info'):
                self.assertEqual({'state': 'error', 'error': "can't start new thread"}, card.dispatch(action, {}))
        # The card itself is not affected.
        self.assertEqual('idle', card.dispatch('list', {})['state'])

    def test_a_failed_set_up_is_reported_by_upload_and_delete_without_a_stack_trace(self):
        os.remove(self.token)
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        card = self.card()
        # Nothing waits for the set-up: the call is refused at once, to be made again.
        self.assertEqual('face_helper_not_set_up:setting_up', card.dispatch('delete', {'target': 'zz_x'})['error'])
        self.assertTrue(self.settled(card))
        # From then on the reason is told.
        self.assertEqual('face_helper_not_set_up:not_set_up_in_tests', card.dispatch('delete', {'target': 'zz_x'})['error'])
        self.assertTrue(self.settled(card))
        result = card.dispatch('upload', {'file': self.uploaded(mp4()), 'name': 'zz_new'})
        self.assertEqual(('error', 'face_helper_not_set_up:not_set_up_in_tests'), (result['state'], result['error']))
        self.assertEqual(['zz_x'], card.registered())
        self.assertEqual([], FakeHelper.seen)

    def refused_once(self):
        """urlopen that finds nothing listening the first time, then answers as it would have."""
        real = face.urllib.request.urlopen
        calls = []

        def open_(request, timeout):
            calls.append(request.full_url)
            if len(calls) == 1:
                raise urllib.error.URLError(ConnectionRefusedError(111, 'Connection refused'))
            return real(request, timeout=timeout)
        return calls, open_

    def test_when_nothing_answers_the_helper_anymore_it_is_set_up_again_and_the_next_call_goes_through(self):
        # With a reboot of the motion board the helper is gone, and with it the use of the token.
        os.remove(self.token)
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        card = self.card()
        calls, open_ = self.refused_once()
        with patch.object(face, '_token_from_driver', TOKEN), patch.object(face, 'setup_helper', return_value=TOKEN) as set_up, \
                patch.object(face.urllib.request, 'urlopen', side_effect=open_):
            # Nothing was sent, so nothing can be repeated: the call is refused...
            first = card.dispatch('delete', {'target': 'zz_x'})
            self.assertEqual(('error', 'face_helper_not_set_up:setting_up'), (first['state'], first['error']))
            self.assertEqual(['zz_x'], card.registered())
            self.assertTrue(self.settled(card))
            # ...the helper is set up again in the background, and the call made again goes through.
            result = card.dispatch('delete', {'target': 'zz_x'})
        self.assertEqual(('completed', 'zz_x', 1, 2), (result['state'], result['deleted'], set_up.call_count, len(calls)))
        self.assertEqual([], card.registered())

    def test_once_the_helper_was_set_up_and_is_gone_again_a_call_is_refused_as_not_set_up(self):
        os.remove(self.token)
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        card = self.card()
        with patch.object(face, 'setup_helper', return_value=TOKEN) as set_up:
            # Set up once, as start does it; the helper stands.
            card.dispatch('start', {})
            self.assertTrue(self.settled(card))
            self.assertEqual('ready', card.dispatch('info', {})['helper'])
            # Then the motion board reboots: nothing answers.
            with patch.object(face.urllib.request, 'urlopen', side_effect=urllib.error.URLError(ConnectionRefusedError(111, 'Connection refused'))):
                first = card.dispatch('delete', {'target': 'zz_x'})
                self.assertTrue(self.settled(card))
                second = card.dispatch('delete', {'target': 'zz_x'})
        # Not "ready" any more: the helper is set up again each time, and each call is refused to be made again.
        for result in (first, second):
            self.assertEqual(('error', 'face_helper_not_set_up:setting_up'), (result['state'], result['error']))
        # Once when the card started, and once more after each call that found the helper gone.
        self.assertEqual(3, set_up.call_count)
        self.assertTrue(self.settled(card))
        self.assertEqual(['zz_x'], card.registered())

    def test_a_token_file_on_the_host_is_kept_when_nothing_answers_and_the_request_is_not_made_again(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        card = self.card()
        calls, open_ = self.refused_once()
        with patch.object(face, 'setup_helper', return_value=TOKEN) as set_up, patch.object(face.urllib.request, 'urlopen', side_effect=open_):
            result = card.dispatch('delete', {'target': 'zz_x'})
        self.assertEqual(('error', 'face_helper_unreachable:URLError', 1, 0), (result['state'], result['error'], len(calls), set_up.call_count))
        self.assertEqual(['zz_x'], card.registered())

    def test_a_request_that_may_have_reached_the_helper_is_not_made_again(self):
        # A timeout says nothing about whether the file reached the screen.
        os.remove(self.token)
        with open(self.registry, 'w') as handle:
            json.dump(['zz_x'], handle)
        card = self.card()
        with patch.object(face, '_token_from_driver', TOKEN), patch.object(face, 'setup_helper', return_value=TOKEN) as set_up, \
                patch.object(face.urllib.request, 'urlopen', side_effect=TimeoutError('timed out')) as opened:
            result = card.dispatch('delete', {'target': 'zz_x'})
        self.assertEqual(('error', 'face_helper_unreachable:TimeoutError', 1, 0), (result['state'], result['error'], opened.call_count, set_up.call_count))
        self.assertEqual(['zz_x'], card.registered())

    def test_show_and_delete_take_a_typed_name_and_the_definition_names_the_vendor_expressions_in_english(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_old', 'zz_gone'], handle)
        properties = self.card({'custom': ['zz_configured']}).get_tool()['inputSchema']['properties']
        for parameter in ('expression', 'target'):
            self.assertEqual(('string', '^[a-z0-9_]{1,32}$'), (properties[parameter]['type'], properties[parameter]['pattern']))
            self.assertNotIn('enum', properties[parameter])
            self.assertNotIn('oneOf', properties[parameter])
        offered = properties['expression']['description'].split('原厂表情：')[1].split('。')[0].split(', ')
        self.assertEqual(list(SHOWABLE), offered)

    def test_a_typed_delete_name_must_be_an_uploaded_expression(self):
        card = self.card()
        self.assertEqual(list(SHOWABLE), [item['name'] for item in card.dispatch('list', {})['expressions']])
        for target in ('none', 'red', 'task_normal'):
            with self.subTest(target=target):
                self.assertEqual('face_expression_not_deletable', card.dispatch('delete', {'target': target})['error'])
        self.assertEqual([], FakeHelper.seen)

    def test_upload_derives_the_name_from_the_file_when_none_is_given(self):
        path = self.uploaded(mp4())
        card = self.card()
        result = card.dispatch('upload', {'file': path, 'name': ''})
        self.assertEqual(('completed', 'clip'), (result['state'], result['expression']))
        self.assertEqual('/face/files/clip', FakeHelper.seen[0][1])
        os.rename(path, os.path.join(UPLOAD_DIR, 'My Clip (2).MP4'))
        result = card.dispatch('upload', {'file': os.path.join(UPLOAD_DIR, 'My Clip (2).MP4'), 'name': ''})
        self.assertEqual('my_clip_2', result['expression'])
        self.assertIn('face_name_invalid', card.dispatch('upload', {'file': path, 'name': 'Bad-Name'})['error'])

    def test_upload_and_delete_do_not_touch_the_screen_while_a_safety_source_is_active_or_unreadable(self):
        path = self.uploaded(mp4())
        for safety in (source(estop=True), {'sources': {}}, {'estop': None, 'fault': None}):
            with self.subTest(safety=safety):
                card = self.card(safety=safety)
                result = card.dispatch('upload', {'file': path, 'name': 'zz_demo'})
                self.assertEqual(('completed', False), (result['state'], result['shown']))
                self.assertTrue(result['warning'].startswith('face_not_shown:face_safety_'))
                self.assertEqual(['zz_demo'], card.registered())
                with open(self.registry, 'w') as handle:
                    json.dump(['zz_demo'], handle)
                result = card.dispatch('delete', {'target': 'zz_demo'})
                self.assertEqual('completed', result['state'])
                self.assertTrue(result['warning'].startswith('face_default_not_shown:face_safety_'))
                self.assertEqual([], card.registered())
                self.assertEqual([], [method for method, _ in card.worker.calls if method == 'face.express'])

    def test_a_power_cut_while_the_list_is_saved_cannot_leave_it_empty(self):
        with open(self.registry, 'w') as handle:
            json.dump(['zz_kept'], handle)
        card = self.card()
        with patch.object(face.json, 'dump', side_effect=OSError('power cut')):
            with self.assertRaises(OSError):
                card._write(['zz_kept', 'zz_new'])
        self.assertEqual(['zz_kept'], card.registered())
        self.assertEqual([], [name for name in os.listdir(os.path.dirname(self.registry)) if name.startswith('.face-custom-')])

    def test_concurrent_uploads_keep_every_name(self):
        path = self.uploaded(mp4())
        card = self.card()
        with ThreadPoolExecutor(max_workers=6) as pool:
            results = list(pool.map(lambda index: card.dispatch('upload', {'file': path, 'name': 'zz_%d' % index})['state'], range(6)))
        self.assertEqual(['completed'] * 6, results)
        self.assertEqual(['zz_%d' % index for index in range(6)], card.registered())
        self.assertEqual([], [name for name in os.listdir(os.path.dirname(self.registry)) if name.endswith('.tmp')])

    def test_two_uploads_of_one_name_admit_one_and_two_deletes_of_one_name_remove_it_once(self):
        path = self.uploaded(mp4())
        card = self.card()
        with ThreadPoolExecutor(max_workers=2) as pool:
            results = sorted(pool.map(lambda _: card.dispatch('upload', {'file': path, 'name': 'zz_same'}).get('error') or 'completed',
                                 range(2)))
        self.assertEqual(['completed', 'face_name_already_used'], results)
        self.assertEqual(1, [target for _, target, _, _ in FakeHelper.seen].count('/face/files/zz_same'))
        self.assertEqual(['zz_same'], card.registered())
        with ThreadPoolExecutor(max_workers=2) as pool:
            results = sorted(pool.map(lambda _: card.dispatch('delete', {'target': 'zz_same'}).get('error') or 'completed',
                                 range(2)))
        self.assertEqual(['completed', 'face_expression_not_deletable'], results)
        self.assertEqual([], card.registered())

    def test_every_vendor_animation_is_reserved_against_upload_and_delete(self):
        spec = importlib.util.spec_from_file_location(
            'face_file_helper', Path(__file__).resolve().parent.parent / 'face_helper' / 'face_file_helper.py')
        board = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(board)
        self.assertEqual(set(board.BUILTIN), set(BUILTIN))
        path = self.uploaded(mp4())
        for name in ('red', 'white', 'color', 'black', 'e_stop', 'fault'):
            with self.subTest(name=name):
                card = self.card()
                self.assertEqual('face_name_already_used', card.dispatch('upload', {'file': path, 'name': name})['error'])
                self.assertEqual('face_expression_not_deletable', card.dispatch('delete', {'target': name})['error'])
                with self.assertRaisesRegex(ValueError, 'face_custom_names_invalid'):
                    self.card({'custom': [name]})
        self.assertEqual([], FakeHelper.seen)

    def test_a_failed_switch_after_the_file_is_on_the_screen_still_reports_the_file_operation_as_done(self):
        # The upload or delete has already happened; an error here would make
        # the caller repeat it and get a misleading refusal.
        path = self.uploaded(mp4())
        remote = worker()
        answer = remote.call.side_effect

        def call(method, **params):
            if method == 'face.express':
                raise RuntimeError('worker_unavailable')
            return answer(method, **params)
        remote.call.side_effect = call
        card = FacePlugin({'registry_file': self.registry}, remote)
        result = card.dispatch('upload', {'file': path, 'name': 'zz_demo'})
        self.assertEqual(('completed', 'zz_demo', False), (result['state'], result['expression'], result['shown']))
        self.assertEqual('face_not_shown:worker_unavailable', result['warning'])
        self.assertEqual(['zz_demo'], card.registered())
        result = card.dispatch('delete', {'target': 'zz_demo'})
        self.assertEqual(('completed', 'zz_demo'), (result['state'], result['deleted']))
        self.assertEqual('face_default_not_shown:worker_unavailable', result['warning'])
        self.assertEqual([], card.registered())

    def test_start_and_info_report_a_status_they_cannot_read_instead_of_raising(self):
        remote = worker()
        answer = remote.call.side_effect
        remote.call.side_effect = lambda method, **params: None if method == 'face.status' else answer(method, **params)
        card = FacePlugin({'registry_file': self.registry}, remote)
        for action in ('start', 'info'):
            with self.subTest(action=action):
                result = card.dispatch(action, {})
                self.assertEqual(('error', 'face_status_invalid'), (result['state'], result['error']))

    def test_an_upload_whose_registry_entry_cannot_be_written_is_taken_back_off_the_screen(self):
        # A file on the screen that the card does not list could never be
        # removed through the card.
        path = self.uploaded(mp4())
        for outcome, message in ((None, 'face_registry_write_failed:file_removed'),
                                 ((502, {'ok': False, 'error': 'screen_unavailable'}), 'face_registry_write_failed:file_left_on_screen')):
            with self.subTest(outcome=outcome):
                FakeHelper.replies = {('DELETE', '/face/files/zz_demo'): outcome} if outcome else {}
                card = self.card()
                with patch.object(FacePlugin, '_write', side_effect=OSError('disk full')):
                    result = card.dispatch('upload', {'file': path, 'name': 'zz_demo'})
                self.assertEqual(('error', message), (result['state'], result['error']))
                self.assertEqual(('DELETE', '/face/files/zz_demo'), [entry[:2] for entry in FakeHelper.seen][-1])
                self.assertEqual([], card.registered())

    def test_upload_refuses_files_outside_the_upload_directory_including_through_dotdot_and_symlinks(self):
        outside = os.path.join(os.path.dirname(UPLOAD_DIR), 'face-outside-%d.mp4' % os.getpid())
        with open(outside, 'wb') as handle:
            handle.write(mp4())
        self.addCleanup(os.remove, outside)
        link = os.path.join(UPLOAD_DIR, 'linked.mp4')
        try:
            os.symlink(outside, link)
        except OSError:
            link = None
        card = self.card()
        for path in [os.path.join(UPLOAD_DIR, '..', os.path.basename(outside))] + ([link] if link else []):
            with self.subTest(path=path):
                result = card.dispatch('upload', {'file': path, 'name': 'zz_x'})
                self.assertEqual(('error', 'face_file_path_invalid'), (result['state'], result['error']))
        self.assertEqual([], FakeHelper.seen)
        self.assertEqual([], card.registered())

    def test_helper_replies_without_a_json_error_are_reported_as_a_code(self):
        path = self.uploaded(mp4())
        cases = [((503, b'<html>Busy</html>'), 'face_helper_rejected:http_503'),
                 ((409, b'{"ok": false}'), 'face_helper_rejected:http_409'),
                 ((200, b'not json'), 'face_helper_rejected:None'),
                 ((200, b'[1, 2]'), 'face_helper_rejected:None')]
        for outcome, message in cases:
            with self.subTest(outcome=outcome):
                FakeHelper.replies = {('PUT', '/face/files/zz_x'): outcome}
                card = self.card()
                result = card.dispatch('upload', {'file': path, 'name': 'zz_x'})
                self.assertEqual(('error', message), (result['state'], result['error']))
                self.assertEqual([], card.registered())

    def test_the_helper_call_ends_before_the_tool_call_budget_runs_out(self):
        with patch.object(face.urllib.request, 'urlopen') as opened:
            opened.return_value.__enter__.return_value.read.return_value = b'{"ok": true}'
            self.assertEqual({'ok': True}, face.helper('DELETE', 'zz_x'))
        self.assertEqual(face.HELPER_TIMEOUT, opened.call_args.kwargs['timeout'])
        # An actuator tool call gives up after 60 s; the helper must answer first.
        self.assertTrue(0 < face.HELPER_TIMEOUT < 60)

    def test_custom_names_are_validated_when_the_card_is_built(self):
        self.assertEqual(SHOWABLE + ('zz_demo', 'hello_2'), self.card({'custom': ['zz_demo', 'hello_2']}).allowed)
        schema = self.card().get_tool()
        self.assertEqual('face', schema['name'])
        self.assertEqual('face', schema['inputSchema']['x-resource'])
        self.assertFalse(schema['inputSchema']['x-is-dangerous'])
        upload = schema['inputSchema']['x-action-params']['upload']['params']
        self.assertEqual(['file', 'name'], upload)
        self.assertEqual(('file', 'mcp'), (schema['inputSchema']['properties']['file']['format'],
                                         schema['inputSchema']['properties']['file']['uploadTo']))
        for action in ('start', 'info', 'show', 'upload', 'delete', 'stop'):
            self.assertNotIn('confirm_motion', schema['inputSchema']['x-action-params'][action]['params'])
        for custom in ('zz_demo', ['e_stop'], ['boot'], ['task_normal'], ['a-b'], ['Demo'], ['x.mp4'], [''], ['a', 'a'], [1], ['x' * 33]):
            with self.subTest(custom=custom), self.assertRaisesRegex(ValueError, 'face_custom_names_invalid'):
                self.card({'custom': custom})


class FaceBackendTests(unittest.TestCase):
    def backend(self):
        rpc = Mock()

        def call(board, service, method, args=None, timeout=3):
            if method == 'GetStatus':
                return {'value': {'expressing': 'idle'}} if args == {'device_id': 'expresser_face'} else {}
            return {}
        rpc.call.side_effect = call
        return NativeBackend(Mock(), rpc, Mock()), rpc

    def test_face_calls_use_the_motion_board_expresser_with_its_device_id(self):
        backend, rpc = self.backend()
        self.assertEqual({'expressing': 'idle'}, backend.call('face.status', {}))
        self.assertEqual({'accepted': True}, backend.call('face.express', {'expression': 'task_normal'}))
        self.assertEqual([('motion', SERVICE, 'GetStatus', {'device_id': 'expresser_face'}),
                          ('motion', SERVICE, 'Express', {'device_id': 'expresser_face', 'what': 'task_normal'})],
                         [(c.args[0], c.args[1], c.args[2], c.args[3]) for c in rpc.call.call_args_list])
        with self.assertRaises(RuntimeError):
            backend.call('face.reset', {})

    def test_expresser_descriptor_ships_in_the_protocol_file(self):
        from google.protobuf import descriptor_pb2, descriptor_pool
        path = Path(__file__).resolve().parent.parent / 'protocol' / 'firmware-0.10.json'
        record = json.loads(path.read_text())['rosanext/expression/grpc/expression.proto']
        pool = descriptor_pool.DescriptorPool()
        pool.Add(descriptor_pb2.FileDescriptorProto.FromString(base64.b64decode(record)))
        service = pool.FindServiceByName(SERVICE)
        self.assertEqual({'Express', 'GetStatus', 'SubscribeStatus'}, set(service.methods_by_name))
        self.assertEqual({'device_id', 'what'}, {field.name for field in service.methods_by_name['Express'].input_type.fields})


class UploadEndpointTests(unittest.TestCase):
    def handler(self, **options):
        from common.vendor_runtime import make_handler
        handler = make_handler(lambda: Mock(), 'ubtrobot-cruzr-y1-driver', 'ubtrobot-cruzr-y1', **options)
        instance = handler.__new__(handler)
        instance.path, instance.rfile = '/file/upload', Mock()
        return handler, instance

    def test_this_driver_accepts_file_uploads_before_json_rpc(self):
        from common import file_intake
        handler, instance = self.handler(upload_max_bytes=4096)
        with patch.object(file_intake, 'serve_upload', return_value=True) as serve, patch.object(handler, 'send_json') as send:
            instance.do_POST()
        serve.assert_called_once_with(instance, max_bytes=4096)
        send.assert_not_called()

    def test_a_driver_that_did_not_ask_for_uploads_still_refuses_them(self):
        from common import file_intake
        handler, instance = self.handler()
        with patch.object(file_intake, 'serve_upload', return_value=True) as serve, patch.object(handler, 'send_json') as send:
            instance.do_POST()
        serve.assert_not_called()
        send.assert_called_once_with(404, {'error': 'not found'})

    def test_run_driver_hands_the_upload_limit_to_its_handler(self):
        import ast
        source = Path(__file__).resolve().parents[3] / 'common' / 'vendor_runtime.py'
        calls = [node for node in ast.walk(ast.parse(source.read_text(encoding='utf-8')))
                 if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'make_handler']
        self.assertEqual(['upload_max_bytes'], [keyword.arg for call in calls for keyword in call.keywords])

    def test_this_driver_opens_uploads_with_a_limit_above_what_the_card_accepts(self):
        import ast
        module = ast.parse((Path(__file__).resolve().parent.parent / 'main.py').read_text(encoding='utf-8'))
        limit = next(node.value for node in module.body if isinstance(node, ast.Assign)
                     and any(isinstance(target, ast.Name) and target.id == 'MAX_UPLOAD_BYTES' for target in node.targets))
        self.assertEqual(4 * 1024 * 1024, eval(compile(ast.Expression(limit), '<main.py>', 'eval'), {'__builtins__': {}}))
        calls = [keyword.value.id for node in ast.walk(module) if isinstance(node, ast.Call)
                 and isinstance(node.func, ast.Name) and node.func.id == 'run_driver'
                 for keyword in node.keywords if keyword.arg == 'upload_max_bytes']
        self.assertEqual(['MAX_UPLOAD_BYTES'], calls)


class SettingsOfTheCardTests(FaceCase):
    """What the user fills in under the card's gear button: the key for the motion board."""

    def test_the_settings_are_offered_next_to_the_card_in_the_canvas_list_and_the_key_is_masked(self):
        definition = self.card().get_tool()
        board_key = definition['configSchema']['properties']['board_key']
        # scope shared is what puts the form behind the button next to the card
        # in the canvas's list of cards; a password field is masked and left
        # out when a solution is packed.
        self.assertEqual(('shared', 'password', 'string', True),
                         (board_key['scope'], board_key['format'], board_key['type'], board_key['x-sensitive']))
        self.assertIs(True, definition['inputSchema']['properties']['board_key']['x-sensitive'])
        # The platform sends what was saved by calling the card's config action.
        self.assertIn('config', definition['inputSchema']['properties']['action']['enum'])
        self.assertEqual(['board_key'], definition['inputSchema']['x-action-params']['config']['params'])

    def test_the_key_saved_in_the_settings_is_kept_and_tried_on_the_board_at_once(self):
        os.remove(self.token)
        card = self.card()
        release = threading.Event()

        def set_up(program):
            release.wait(5)
            return TOKEN
        with patch.object(face, 'store_key', return_value=True) as kept, patch.object(face, 'setup_helper', side_effect=set_up):
            saved = card.dispatch('config', {'board_key': PASTED_KEY, 'instance_id': 'card-7', '_tool_name': 'face'})
            # The card does not wait for the board; whether the key is accepted shows in info.
            self.assertEqual(('completed', 'setting_up'), (saved['state'], saved['helper']))
            release.set()
            self.assertTrue(self.settled(card))
            self.assertEqual(('ready', 'ready'), (card.dispatch('info', {})['helper'], card.dispatch('start', {})['helper']))
        self.assertEqual([call(PASTED_KEY)], kept.call_args_list)
        self.assertNotIn(PASTED_KEY, json.dumps(saved))

    def test_a_key_that_cannot_be_used_is_refused_with_a_code_and_nothing_of_it_is_repeated(self):
        os.remove(self.token)
        card = self.card()
        for reason in ('board_key_not_a_private_key', 'board_key_unusable', 'driver_store_unwritable'):
            with self.subTest(reason=reason):
                refusing = patch.object(face, 'store_key', side_effect=face.HelperSetupError(reason))
                set_up = patch.object(face, 'setup_helper')
                with refusing as kept, set_up as setting_up:
                    saved = card.dispatch('config', {'board_key': PASTED_KEY})
                # Refused when it is saved, so that the one who pasted it sees it at once.
                self.assertEqual(('error', 'face_board_key_rejected:' + reason), (saved['state'], saved['error']))
                self.assertNotIn(PASTED_KEY, json.dumps(saved))
                # Nothing was tried on the board, and the card is as it was.
                # (Its own record is read: info would be the first try at the board.)
                self.assertEqual(([], 1, 'not_set_up'), (setting_up.call_args_list, kept.call_count, face.helper_stand()))

    def test_what_was_saved_without_a_key_changes_nothing(self):
        os.remove(self.token)
        card = self.card()
        for saved_values in ({}, {'instance_id': 'card-7'}, {'board_key': '   '}):
            with self.subTest(saved_values=saved_values), patch.object(face, 'store_key') as kept:
                self.assertEqual('idle', card.dispatch('config', saved_values)['state'])
            self.assertEqual([], kept.call_args_list)

    def test_the_key_sent_again_at_every_start_does_not_set_the_helper_up_all_over(self):
        os.remove(self.token)
        card = self.card()
        with patch.object(face, 'store_key', side_effect=[True, False, False]) as kept, patch.object(face, 'setup_helper', return_value=TOKEN) as set_up:
            card.dispatch('config', {'board_key': PASTED_KEY})
            self.assertTrue(self.settled(card))
            for _ in range(2):
                # The platform sends what was saved again at every start of the card.
                again = card.dispatch('config', {'board_key': PASTED_KEY})
                self.assertEqual(('completed', 'ready'), (again['state'], again['helper']))
        self.assertEqual(3, kept.call_count)
        self.assertEqual(1, set_up.call_count)

    def test_info_tells_where_the_key_comes_from(self):
        for source in ('card_settings', 'deployment', 'none'):
            with self.subTest(source=source), patch.object(face, 'key_source', return_value=source):
                self.assertEqual(source, self.card().dispatch('info', {})['helper_key'])


if __name__ == '__main__':
    unittest.main()
