"""Exercise the Q1 relay accept loop without a camera or a listening port."""

import subprocess
import unittest
from unittest.mock import MagicMock, Mock, call, patch

from primebot.q1 import camera_relay


PEER = "192.0.2.2"
COMMAND = ["gst-launch-1.0", "videotestsrc"]


class CameraRelayTest(unittest.TestCase):
    def serve(self, connections, start_capture=None, probes=0, early_close=False):
        with patch.object(camera_relay, "socket") as sockets, \
                patch.object(camera_relay, "select") as events, \
                patch.object(camera_relay.subprocess, "Popen", side_effect=start_capture) as spawn:
            listener = sockets.create_server.return_value.__enter__.return_value
            self.listener = listener
            listener.accept.side_effect = [*connections, StopIteration("end of clients")]
            probe_events = iter([listener] * probes)

            def ready(readers, writers, errors, timeout):
                stream = readers[0]
                if listener not in readers:
                    return ([stream] if early_close else []), [], []
                return [next(probe_events, stream)], [], []

            events.select.side_effect = ready
            with self.assertRaisesRegex(StopIteration, "end of clients"):
                camera_relay.serve(("192.0.2.1", 15848), PEER, COMMAND)
            return spawn

    def test_non_peer_is_closed_without_starting_capture(self):
        stranger = MagicMock()
        spawn = self.serve([(stranger, ("192.0.2.3", 1000))])
        spawn.assert_not_called()
        stranger.__exit__.assert_called_once()

    def test_probe_rejecting_a_new_session_does_not_open_the_isp(self):
        probe = MagicMock()
        spawn = self.serve([(probe, (PEER, 1))], early_close=True)
        probe.sendall.assert_called_once()
        spawn.assert_not_called()
        probe.__exit__.assert_called_once()

    def test_clock_probes_share_the_session_without_writing_into_jpegs_or_restarting_capture(self):
        stream, stranger, closed, reader, probe = (MagicMock() for _ in range(5))
        closed.recv.return_value = probe.recv.return_value = b"?"
        closed.sendall.side_effect = BrokenPipeError
        reader.recv.side_effect = TimeoutError
        capture = Mock(stdout=None, stderr=None)
        capture.poll.return_value = None
        with patch.object(camera_relay.time, "monotonic_ns", side_effect=[1, 2, 3]):
            spawn = self.serve([(stream, (PEER, 1)), (stranger, ("192.0.2.3", 2)),
                                (closed, (PEER, 3)), (reader, (PEER, 4)), (probe, (PEER, 5))],
                               lambda *a, **kw: capture, probes=4)
        spawn.assert_called_once_with(COMMAND, stdin=subprocess.DEVNULL, stdout=stream)
        hello = b"Q1CLK1:0000000000000001\n"
        stream.sendall.assert_called_once_with(hello)
        stranger.sendall.assert_not_called()
        reader.sendall.assert_not_called()
        reader.settimeout.assert_called_once_with(0.01)
        probe.settimeout.assert_called_once_with(0.01)
        probe.sendall.assert_called_once_with(hello + b"Q1CLK1:0000000000000003\n")
        capture.wait.assert_called_once()

    def test_reset_between_select_and_accept_never_blocks_or_restarts_video(self):
        stream = MagicMock()
        capture = Mock(stdout=None, stderr=None)
        capture.poll.return_value = None
        spawn = self.serve([(stream, (PEER, 1)), BlockingIOError()], lambda *a, **kw: capture, probes=1)
        spawn.assert_called_once()
        capture.wait.assert_called_once()
        self.assertEqual(self.listener.setblocking.call_args_list, [call(False), call(True)])

    def test_eof_reaps_capture_before_peer_reconnects(self):
        first, second = MagicMock(), MagicMock()
        captures = [Mock(stdout=None, stderr=None) for _ in range(2)]
        for capture in captures:
            capture.poll.return_value = None

        def start_capture(command, *, stdin, stdout):
            if stdout is second:
                captures[0].wait.assert_called_once()
            return captures[0] if stdout is first else captures[1]

        spawn = self.serve([(first, (PEER, 1001)), (second, (PEER, 1002))], start_capture)
        self.assertEqual(spawn.call_args_list, [
            call(COMMAND, stdin=subprocess.DEVNULL, stdout=first),
            call(COMMAND, stdin=subprocess.DEVNULL, stdout=second),
        ])
        for capture in captures:
            capture.terminate.assert_called_once_with()
            capture.wait.assert_called_once()
        for stream in (first, second):
            self.assertRegex(stream.sendall.call_args.args[0], rb"^Q1CLK1:[0-9a-f]{16}\n$")
