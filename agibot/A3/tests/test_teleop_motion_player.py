"""Offline MDU service tests. No host applications or sockets are opened."""

import errno
from pathlib import Path
import shlex
import subprocess
import sys
import unittest
from unittest.mock import call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3 import teleop_motion_player as mp


class MotionPlayerTest(unittest.TestCase):
    def setUp(self):
        self.probe = self.mock("_probe")
        self.request = self.mock("_request")
        self.mock("_TRANSITION_S", 0.)
        self.player = mp.MotionPlayer()

    def mock(self, name, *args):
        p = patch.object(mp, name, *args)
        self.addCleanup(p.stop)
        return p.start()

    def test_failed_stop_still_requires_ack_even_if_the_port_closed(self):
        self.probe.side_effect = ["active", "stopped"]
        self.request.side_effect = subprocess.TimeoutExpired("ssh", 15)
        with self.assertRaisesRegex(RuntimeError, "motion_player_stop_app_failed"):
            self.player.set_running(False)
        self.assertEqual(self.player.status(), {"state": "stopped", "error": "motion_player_stop_app_failed"})
        self.request.assert_called_once_with("stop_app", "10.42.10.12")

    def test_lost_start_reply_requires_active_listener(self):
        self.probe.side_effect = ["stopped", "stopped", "stopped", "active"]
        self.request.side_effect = OSError("simulated ssh failure")
        with self.assertRaisesRegex(RuntimeError, "motion_player_start_app_failed"):
            self.player.set_running(True)
        self.assertEqual(self.player.status()["state"], "stopped")
        self.assertEqual(self.player.set_running(True), {"state": "active", "error": None})
        self.assertEqual(self.request.call_args_list, [call("start_app", "10.42.10.12")] * 2)

    def test_custom_host_used_for_both_sides_of_each_transition(self):
        host = "172.19.0.42"
        player = mp.MotionPlayer(host)
        self.probe.side_effect = ["active", "stopped", "stopped", "active"]
        player.set_running(False)
        player.set_running(True)
        self.assertEqual(self.probe.call_args_list, [call(host)] * 4)
        self.assertEqual(self.request.call_args_list, [call("stop_app", host), call("start_app", host)])


class TransportTest(unittest.TestCase):
    @patch.object(mp.subprocess, "run")
    def test_invalid_target_rejected_before_ssh(self, run):
        for host in (None, 42, True, "", "mdu", "10.42.10.12:22", "10.42.10.12\n", "10.1.1.1@other",
                     "-oProxyCommand=bad", "127.0.0.1", "0.0.0.0", "169.254.1.1", "8.8.8.8", "::1"):
            with self.subTest(host=host):
                with self.assertRaisesRegex(ValueError, "invalid_mdu_host"):
                    mp.MotionPlayer(host)
                with self.assertRaisesRegex(ValueError, "invalid_mdu_host"):
                    mp._request("stop_app", host)
        run.assert_not_called()

    @patch.object(mp.socket, "socket")
    def test_only_refused_counts_as_stopped(self, socket):
        sock = socket.return_value.__enter__.return_value
        for code, expected in ((0, "active"), (errno.ECONNREFUSED, "stopped"),
                               (errno.ETIMEDOUT, "unknown"), (errno.EHOSTUNREACH, "unknown")):
            sock.connect_ex.return_value = code
            self.assertEqual(mp._probe("192.168.5.12"), expected)
        sock.connect_ex.side_effect = OSError("network unavailable")
        self.assertEqual(mp._probe("192.168.5.12"), "unknown")
        sock.connect_ex.assert_called_with(("192.168.5.12", 56444))
        self.assertLess(sock.settimeout.call_args.args[0], 1.)

    @patch.object(mp.subprocess, "run")
    def test_fixed_trusted_mdu_command(self, run):
        with self.assertRaises(ValueError):
            mp._request("restart_app", mp.DEFAULT_MDU_HOST)
        run.assert_not_called()
        run.return_value.stdout = b'{"status":"success"}\n200'
        for action in ("stop_app", "start_app"):
            mp._request(action, "192.168.5.12")
            args = run.call_args.args[0]
            options = run.call_args.kwargs
            self.assertEqual(args[:10], ["/usr/bin/nsenter", "-t", "1", "-r", "--",
                             "/usr/sbin/runuser", "-u", "agi", "--", "/usr/bin/ssh"])
            self.assertIn("StrictHostKeyChecking=yes", args)
            self.assertIn("BatchMode=yes", args)
            self.assertEqual(args[-2], "agi@192.168.5.12")
            self.assertIn('/usr/bin/hostname -s)" = mdu &&', args[-1])
            self.assertIn("--noproxy '*'", args[-1])
            self.assertIn("""--data '{"app_name":"motion_player"}'""", args[-1])
            self.assertTrue(args[-1].endswith("http://127.0.0.1:50080/json/" + action))
            self.assertFalse(options.get("shell"))
            self.assertTrue(options["check"])
            # The MDU allows 10 s for stopping. Field replies took 4.17–5.21 s.
            curl = shlex.split(args[-1])
            http_timeout = float(curl[curl.index("--max-time") + 1])
            self.assertGreater(http_timeout, 10)
            self.assertGreater(options["timeout"], http_timeout + 2)
            self.assertLessEqual(options["timeout"], 15)
            self.assertEqual(options["env"], {"PATH": "/usr/bin:/bin"})

    @patch.object(mp.subprocess, "run")
    def test_response_requires_direct_http_success_and_json_ack(self, run):
        for output in (b'{"status":"failed"}\n200', b'{"status":"success"}\n302',
                       b'{"status":"success"}', b'[]\n200', b'invalid\n200', b' ' * 8193 + b'{}\n200'):
            run.return_value.stdout = output
            with self.assertRaises((RuntimeError, ValueError)):
                mp._request("stop_app", mp.DEFAULT_MDU_HOST)


if __name__ == "__main__":
    unittest.main()
