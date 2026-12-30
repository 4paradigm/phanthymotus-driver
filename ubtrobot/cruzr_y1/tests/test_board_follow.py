"""The board session: what it sends, what it reads back, and how it says it ended."""
import base64
import importlib.util
import io
import json
import subprocess
import tarfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import board_follow
import board_home
import board_play
import board_login

URDF = '<robot name="cruzr_y1"><link name="base_link"/></robot>'


class FakeStdin:
    def __init__(self):
        self.written = []
        self.closed = False

    def write(self, text):
        self.written.append(text)

    def flush(self):
        pass

    def close(self):
        self.closed = True


class FakeProcess:
    def __init__(self, events=(), exits=True, final_code=0):
        self.stdin = FakeStdin()
        self.stdout = io.StringIO(''.join(json.dumps(event) + '\n' for event in events))
        self.stderr = io.StringIO('')
        self.returncode = None
        self.exits = exits
        self.final_code = final_code
        self.terminated = False
        self.killed = False

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        if not self.exits:
            raise subprocess.TimeoutExpired('ssh', timeout)
        self.returncode = self.final_code
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.exits = True

    def kill(self):
        self.killed = True
        self.exits = True
        self.returncode = -9


class PayloadTests(unittest.TestCase):
    def test_the_payload_carries_the_runner_the_arm_model_and_the_urdf(self):
        raw = base64.b64decode(board_follow._payload(URDF))
        with tarfile.open(fileobj=io.BytesIO(raw), mode='r:gz') as archive:
            names = set(archive.getnames())
            self.assertEqual({'follow_runner.py', 'play_runner.py', 'home_runner.py', 'bias_runner.py', 'arm_home.py',
                              'arm_follow.py', 'arm_model.py', 'arm_collision.py', 'joint_contract.py',
                              'armlink.py', 'wrist_coupling.py',
                              'cruzr_y1.urdf'}, names - {'arm_link.c', 'arm_link.so'})
            self.assertEqual(1, len(names & {'arm_link.c', 'arm_link.so'}))
            self.assertEqual(b'<robot', archive.extractfile('cruzr_y1.urdf').read()[:6])

    def test_a_session_without_a_model_never_asks_the_board(self):
        with patch.object(board_login, 'ssh_command') as ssh:
            with self.assertRaises(board_follow.BoardFollowError) as caught:
                board_follow.BoardFollow(None).start(60)
        self.assertEqual('arm_urdf_unavailable', caught.exception.reason)
        ssh.assert_not_called()

    def test_the_remote_script_runs_the_runner_in_the_motion_container(self):
        command = board_follow._remote(board_follow._payload(URDF), 30, 'left')
        script = base64.b64decode(command[len('sh -c "$(echo '):-len(' | base64 -d)"')]).decode()
        self.assertIn('walker-motion', script)
        self.assertIn('manipulation_robot_app-', script)
        self.assertIn('docker', script)
        self.assertIn('gcc', script)
        self.assertIn('follow_runner.py', script)
        self.assertIn('timeout --signal=TERM', script)
        self.assertNotIn('--kill-after', script)
        # The runner's stdin is still the SSH connection, for the stop line.
        self.assertNotIn('base64 -d | sh', script)

    def test_the_remote_script_names_the_arm_to_follow(self):
        for side in ('left', 'right', 'both'):
            with self.subTest(side=side):
                command = board_follow._remote(board_follow._payload(URDF), 30, side)
                script = base64.b64decode(command[len('sh -c "$(echo '):-len(' | base64 -d)"')]).decode()
                self.assertIn('follow_runner.py "$T" 30 ' + side, script)

    def test_the_remote_script_can_name_one_joint(self):
        command = board_follow._remote(board_follow._payload(URDF), 30, 'left', 'elbow_yaw')
        script = base64.b64decode(command[len('sh -c "$(echo '):-len(' | base64 -d)"')]).decode()
        self.assertIn('follow_runner.py "$T" 30 left elbow_yaw', script)


class SessionTests(unittest.TestCase):
    def start(self, events, side='left', **kw):
        process = FakeProcess(events, **kw)
        follow = board_follow.BoardFollow(URDF, popen=lambda *args, **kwargs: process)
        with patch.object(board_login, 'ssh_command', return_value=['ssh', 'board', 'cmd']) as ssh:
            follow.start(60, side)
        self.command = ssh.call_args.args[0]
        return follow, process

    def test_both_arms_can_be_guided_in_one_session(self):
        follow, process = self.start([{'event': 'ready', 'arm': 'both'},
                                      {'event': 'ended', 'reason': 'stopped'}], side='both')
        self.assertEqual('ready', follow.next_event(1)['event'])
        self.assertEqual('stopped', follow.stop(0.5)['reason'])
        script = base64.b64decode(self.command[len('sh -c "$(echo '):-len(' | base64 -d)"')]).decode()
        self.assertIn('follow_runner.py "$T" 60 both', script)

    def test_events_are_read_and_an_asked_end_is_confirmed(self):
        follow, process = self.start([{'event': 'ready', 'arm': 'left'},
                                      {'event': 'ended', 'reason': 'stopped'}])
        self.assertEqual('ready', follow.next_event(1)['event'])
        self.assertEqual('ended', follow.next_event(1)['event'])
        self.assertEqual('stopped', follow.stop(0.5)['reason'])
        self.assertEqual('stop\n', process.stdin.written[-1])
        self.assertTrue(all(line in ('ping\n', 'stop\n') for line in process.stdin.written))
        self.assertTrue(process.stdin.closed)

    def test_a_session_that_ended_by_itself_is_not_asked_again(self):
        follow, process = self.start([{'event': 'ready'},
                                      {'event': 'ended', 'reason': 'arm_does_not_follow'}])
        follow.next_event(1)
        follow.next_event(1)
        process.returncode = 0
        self.assertEqual('arm_does_not_follow', follow.stop(0.5)['reason'])
        self.assertNotIn('stop\n', process.stdin.written)

    def test_the_session_is_kept_alive_by_a_ping(self):
        with patch.object(board_follow, 'HEARTBEAT_SEND_S', .02):
            follow, process = self.start([{'event': 'ready'}, {'event': 'ended', 'reason': 'stopped'}])
            self.assertEqual('ready', follow.next_event(1)['event'])
            deadline = time.time() + 1
            while 'ping\n' not in process.stdin.written and time.time() < deadline:
                time.sleep(.01)
            self.assertIn('ping\n', process.stdin.written)
            follow.stop(0.5)
            written = len(process.stdin.written)
            time.sleep(.1)
            self.assertEqual(written, len(process.stdin.written))

    def test_an_end_that_cannot_be_confirmed_is_reported(self):
        follow, process = self.start([{'event': 'ready'}], exits=False)
        follow.next_event(1)
        with self.assertRaises(board_follow.BoardFollowError) as caught:
            follow.stop(0.05)
        self.assertTrue(caught.exception.reason.startswith('hand_guiding_stop_unconfirmed'))
        self.assertTrue(process.terminated)

    def test_an_ssh_error_is_a_short_reason_without_the_key(self):
        follow = board_follow.BoardFollow(URDF)
        with patch.object(board_login, 'ssh_command', side_effect=board_login.BoardError('board_key_missing')):
            with self.assertRaises(board_follow.BoardFollowError) as caught:
                follow.start(60)
        self.assertEqual('board_key_missing', caught.exception.reason)
        self.assertIsNone(follow.process)

    def test_a_session_that_never_started_needs_no_stop(self):
        follow = board_follow.BoardFollow(URDF)
        self.assertEqual('not_started', follow.stop()['reason'])

    def test_a_payload_that_would_not_fit_the_exec_request_is_refused(self):
        follow = board_follow.BoardFollow(URDF)
        with patch.object(board_follow, 'MAX_COMMAND_BYTES', 10):
            with patch.object(board_login, 'ssh_command', return_value=['ssh', 'board', 'x' * 100]):
                with self.assertRaises(board_follow.BoardFollowError) as caught:
                    follow.start(60)
        self.assertEqual('payload_too_large', caught.exception.reason)
        self.assertIsNone(follow.process)

    def test_an_unknown_joint_is_refused_before_the_board_is_asked(self):
        follow = board_follow.BoardFollow(URDF)
        with patch.object(board_login, 'ssh_command') as ssh:
            with self.assertRaises(board_follow.BoardFollowError) as caught:
                follow.start(60, 'left', 'not_a_joint')
        self.assertEqual('invalid_joint', caught.exception.reason)
        ssh.assert_not_called()


class CommandReaderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1] / 'resource' / 'follow_runner.py'
        spec = importlib.util.spec_from_file_location('follow_runner_under_test', path)
        cls.runner = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.runner)

    def read(self, text):
        stop, last = threading.Event(), [0.0]
        self.runner.read_commands(io.StringIO(text), stop, last)
        return stop.is_set(), last[0]

    def test_pings_keep_the_session_alive_until_stdin_ends(self):
        ended, last = self.read('ping\nping\n')
        self.assertTrue(ended)
        self.assertGreater(last, 0)

    def test_a_stop_line_ends_the_session_at_once(self):
        def lines():
            yield 'stop\n'
            time.sleep(5)
            yield 'ping\n'

        stop, last = threading.Event(), [0.0]
        thread = threading.Thread(target=self.runner.read_commands, args=(lines(), stop, last), daemon=True)
        thread.start()
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertTrue(stop.is_set())
        self.assertEqual(0.0, last[0])

    def test_one_joint_can_be_selected_by_name(self):
        self.assertEqual((4,), self.runner.free_joints('elbow_yaw'))
        self.assertEqual((0, 1, 2, 3, 4, 5, 6), self.runner.free_joints('all'))
        with self.assertRaisesRegex(ValueError, 'unknown joint'):
            self.runner.free_joints('elbow_sideways')


class PlaybackBoardTests(unittest.TestCase):
    def record(self):
        return {'arms': ['left'], 'angle_unit': 'deg', 'times_ms': [0, 50],
                'points': [{'left': [0.0] * 7}, {'left': [0.0] * 7}]}

    def test_a_playback_session_uploads_the_trajectory_and_starts_the_play_runner(self):
        process = FakeProcess(events=[{'event': 'ready'},
                                      {'event': 'ended', 'reason': 'done'}])
        run = Mock(return_value=subprocess.CompletedProcess([], 0, b'', b''))
        play = board_play.BoardPlay(URDF, popen=lambda *args, **kwargs: process, run=run)
        with patch.object(board_login, 'ssh_command', return_value=['ssh', 'board', 'cmd']) as ssh:
            play.start(self.record(), 0.5, 30)
        self.assertEqual(1, run.call_count)
        self.assertEqual(self.record(), json.loads(run.call_args.kwargs['input']))
        self.assertEqual(2, ssh.call_count)
        scripts = [base64.b64decode(
            call.args[0][len('sh -c "$(echo '):-len(' | base64 -d)"')]).decode()
            for call in ssh.call_args_list]
        self.assertTrue(any('play_runner.py "$T" 0.5 /tmp/y1play-' in script for script in scripts))
        self.assertEqual('ready', play.next_event(1)['event'])
        self.assertEqual('done', play.stop(0.5)['reason'])
        self.assertIn('stop\n', process.stdin.written)

    def test_a_failed_upload_starts_no_session(self):
        run = Mock(return_value=subprocess.CompletedProcess([], 1, b'', b'no room'))
        popen = Mock()
        play = board_play.BoardPlay(URDF, popen=popen, run=run)
        with patch.object(board_login, 'ssh_command', return_value=['ssh', 'board', 'cmd']):
            with self.assertRaises(board_play.BoardPlayError) as caught:
                play.start(self.record(), 0.5, 30)
        self.assertTrue(caught.exception.reason.startswith('trajectory_upload_failed:'))
        self.assertIsNone(play.process)
        popen.assert_not_called()

    def test_missing_board_login_is_reported_before_upload(self):
        run = Mock()
        play = board_play.BoardPlay(URDF, run=run)
        with patch.object(board_login, 'ssh_command', side_effect=board_login.BoardError('board_key_missing')):
            with self.assertRaises(board_play.BoardPlayError) as caught:
                play.start(self.record(), 0.5, 30)
        self.assertEqual('board_key_missing', caught.exception.reason)
        run.assert_not_called()

    def test_a_bad_urdf_is_rejected_before_upload(self):
        run = Mock()
        play = board_play.BoardPlay('not-a-robot-urdf', run=run)
        with self.assertRaises(board_play.BoardPlayError):
            play.start(self.record(), 0.5, 30)
        run.assert_not_called()

    def test_an_oversized_play_command_is_rejected_before_upload(self):
        run = Mock()
        play = board_play.BoardPlay(URDF, run=run)
        with patch.object(board_play, 'MAX_COMMAND_BYTES', 10), \
                patch.object(board_login, 'ssh_command', return_value=['ssh', 'board', 'x' * 100]):
            with self.assertRaises(board_play.BoardPlayError) as caught:
                play.start(self.record(), 0.5, 30)
        self.assertEqual('payload_too_large', caught.exception.reason)
        run.assert_not_called()


class HomeBoardTests(unittest.TestCase):
    def test_a_home_session_runs_the_home_runner(self):
        process = FakeProcess(events=[{'event': 'ready', 'arms': ['left'], 'skipped': {'right': 'already_home'}},
                                      {'event': 'ended', 'reason': 'done', 'arms': ['left'],
                                       'skipped': {'right': 'already_home'}, 'off_home_deg': {}}])
        home = board_home.BoardHome(URDF, popen=lambda *args, **kwargs: process)
        with patch.object(board_login, 'ssh_command', return_value=['ssh', 'board', 'cmd']) as ssh:
            home.start()
        script = base64.b64decode(
            ssh.call_args.args[0][len('sh -c "$(echo '):-len(' | base64 -d)"')]).decode()
        self.assertIn('home_runner.py "$T"', script)
        self.assertEqual('ready', home.next_event(1)['event'])
        self.assertEqual('done', home.stop(0.5)['reason'])
        self.assertIn('stop\n', process.stdin.written)

    def test_missing_board_login_is_reported_before_a_home_session_starts(self):
        home = board_home.BoardHome(URDF)
        with patch.object(board_login, 'ssh_command', side_effect=board_login.BoardError('board_key_missing')):
            with self.assertRaises(board_home.BoardHomeError) as caught:
                home.start()
        self.assertEqual('board_key_missing', caught.exception.reason)
        self.assertIsNone(home.process)


if __name__ == '__main__':
    unittest.main()
