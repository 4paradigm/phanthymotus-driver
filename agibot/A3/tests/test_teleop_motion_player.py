"""Offline MDU handoff tests. No host applications or sockets are opened."""

import errno
from pathlib import Path
import shlex
import subprocess
import sys
import unittest
from unittest.mock import call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3 import teleop_motion_player as mp


class HandoffTest(unittest.TestCase):
    def setUp(self):
        self.probe = self.mock("_probe")
        self.request = self.mock("_request")
        self.mock("_TRANSITION_S", 0.)
        self.handoff = mp.MotionPlayerHandoff(True)

    def mock(self, name, *args):
        p = patch.object(mp, name, *args)
        self.addCleanup(p.stop)
        return p.start()

    def test_status_is_a_local_copy_and_initially_stopped_never_starts(self):
        self.handoff.status()["owned"] = True
        self.handoff.restore()
        self.probe.assert_not_called()
        self.probe.return_value = "stopped"
        self.handoff.acquire()
        self.handoff.acquire()
        self.assertFalse(self.handoff.owned)
        self.handoff.restore()
        self.handoff.restore()
        self.probe.assert_called_once_with()
        self.request.assert_not_called()

    def test_success_idempotent_and_reusable(self):
        self.probe.side_effect = ["active", "stopped", "stopped", "active", "stopped"]
        self.handoff.acquire()
        self.handoff.acquire()
        self.assertTrue(self.handoff.owned)
        self.assertEqual(self.handoff.status()["state"], "stopped")
        self.handoff.restore()
        self.handoff.restore()
        self.assertFalse(self.handoff.owned)
        self.assertEqual(self.handoff.status()["state"], "active")
        self.handoff.acquire()
        self.handoff.restore()
        self.assertEqual(self.request.call_args_list, [call("stop_app"), call("start_app")])

    def test_disable_and_unknown_never_switch_the_manager(self):
        self.probe.return_value = "active"
        with self.assertRaisesRegex(RuntimeError, "still_listening"):
            mp.MotionPlayerHandoff(False).acquire()
        with self.assertRaises(ValueError):
            mp.MotionPlayerHandoff("false")
        self.probe.return_value = "unknown"
        with self.assertRaisesRegex(RuntimeError, "unverifiable"):
            self.handoff.acquire()
        self.handoff.restore()
        self.request.assert_not_called()

    def test_external_restart_needs_no_second_start(self):
        self.probe.side_effect = ["active", "stopped", "active"]
        self.handoff.acquire()
        self.handoff.restore()
        self.request.assert_called_once_with("stop_app")
        self.assertFalse(self.handoff.owned)

    def test_stop_succeeded_but_reply_lost_restore_is_still_required(self):
        self.probe.side_effect = ["active", "stopped", "stopped", "active"]
        self.request.side_effect = [subprocess.TimeoutExpired("ssh", 5), None]
        with self.assertRaisesRegex(RuntimeError, "stop_app_failed"):
            self.handoff.acquire()
        self.assertTrue(self.handoff.owned)
        with self.assertRaisesRegex(RuntimeError, "restore_pending"):
            self.handoff.acquire()
        self.handoff.restore()
        self.assertFalse(self.handoff.owned)
        self.assertIsNone(self.handoff.status()["error"])
        self.assertEqual(self.request.call_args_list, [call("stop_app"), call("start_app")])

    def test_stop_never_took_effect_no_later_restore(self):
        self.probe.side_effect = ["active", "active", "stopped"]
        with self.assertRaisesRegex(RuntimeError, "stop_app_timeout"):
            self.handoff.acquire()
        self.handoff.restore()
        self.assertFalse(self.handoff.owned)
        self.request.assert_called_once_with("stop_app")

    def test_unknown_after_request_keeps_pending_until_retry(self):
        self.probe.side_effect = ["active", "unknown", "unknown", "stopped", "active"]
        with self.assertRaisesRegex(RuntimeError, "unverifiable"):
            self.handoff.acquire()
        with self.assertRaisesRegex(RuntimeError, "unverifiable"):
            self.handoff.restore()
        self.assertTrue(self.handoff.owned)
        self.request.assert_called_once_with("stop_app")
        self.handoff.restore()
        self.assertFalse(self.handoff.owned)

    def test_start_failed_then_retry_lost_reply_but_active(self):
        self.probe.side_effect = ["active", "stopped", "stopped", "stopped", "stopped", "active"]
        self.request.side_effect = [None, None, OSError("simulated ssh failure")]
        self.handoff.acquire()
        with self.assertRaisesRegex(RuntimeError, "start_app_timeout"):
            self.handoff.restore()
        self.assertTrue(self.handoff.owned)
        self.handoff.restore()
        self.assertFalse(self.handoff.owned)
        self.assertEqual(self.handoff.status()["state"], "active")
        self.assertIsNone(self.handoff.status()["error"])
        self.handoff.restore()
        self.assertEqual(self.request.call_count, 3)

    def test_lost_start_reply_without_listener_stays_pending(self):
        self.probe.side_effect = ["active", "stopped", "stopped", "stopped", "stopped", "active"]
        self.request.side_effect = [None, RuntimeError("motion_player_request_rejected"), None]
        self.handoff.acquire()
        with self.assertRaisesRegex(RuntimeError, "start_app_failed"):
            self.handoff.restore()
        self.assertTrue(self.handoff.owned)
        self.assertEqual(self.handoff.status()["state"], "stopped")
        self.handoff.restore()
        self.assertFalse(self.handoff.owned)
        self.assertEqual(self.request.call_args_list, [call("stop_app"), call("start_app"), call("start_app")])

    def test_delayed_transition_waits_for_port(self):
        self.probe.side_effect = ["active", "unknown", "active", "stopped"]
        with patch.object(mp, "_TRANSITION_S", 1.), patch.object(mp.time, "sleep") as sleep:
            self.handoff.acquire()
        self.assertEqual(sleep.call_count, 2)
        self.assertTrue(self.handoff.owned)
        self.request.assert_called_once_with("stop_app")


class TransportTest(unittest.TestCase):
    @patch.object(mp.socket, "socket")
    def test_only_refused_counts_as_stopped(self, socket):
        sock = socket.return_value.__enter__.return_value
        for code, expected in ((0, "active"), (errno.ECONNREFUSED, "stopped"),
                               (errno.ETIMEDOUT, "unknown"), (errno.EHOSTUNREACH, "unknown")):
            sock.connect_ex.return_value = code
            self.assertEqual(mp._probe(), expected)
        sock.connect_ex.side_effect = OSError("network unavailable")
        self.assertEqual(mp._probe(), "unknown")
        sock.connect_ex.assert_called_with(("10.42.10.12", 56444))
        self.assertLess(sock.settimeout.call_args.args[0], 1.)

    @patch.object(mp.subprocess, "run")
    def test_fixed_trusted_mdu_command(self, run):
        with self.assertRaises(ValueError):
            mp._request("restart_app")
        run.assert_not_called()
        run.return_value.stdout = b'{"status":"success"}\n200'
        for action in ("stop_app", "start_app"):
            mp._request(action)
            args = run.call_args.args[0]
            options = run.call_args.kwargs
            self.assertEqual(args[:10], ["/usr/bin/nsenter", "-t", "1", "-r", "--",
                             "/usr/sbin/runuser", "-u", "agi", "--", "/usr/bin/ssh"])
            self.assertIn("StrictHostKeyChecking=yes", args)
            self.assertIn("BatchMode=yes", args)
            self.assertEqual(args[-2], "agi@10.42.10.12")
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
                mp._request("stop_app")


if __name__ == "__main__":
    unittest.main()
