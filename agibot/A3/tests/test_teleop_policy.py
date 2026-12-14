"""离线验证 ADU 应用管理。进程表、HTTP 和等待均由测试替代。"""

import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch


DRIVER_DIR = Path(__file__).resolve().parents[1]
if str(DRIVER_DIR) not in sys.path:
    sys.path.insert(0, str(DRIVER_DIR))

from teleop_policy import HumanoidPolicy, _policy_running


SUCCESS = {"status": "success"}
IDLE = {"restore_pending": False, "error": None}


class HumanoidPolicyTest(unittest.TestCase):
    def setUp(self):
        self.probe = Mock(return_value=True)
        self.request = Mock(return_value=SUCCESS)
        self.sleep = Mock()
        self.policy = HumanoidPolicy(probe=self.probe, request=self.request, sleep=self.sleep)

    def test_initially_stopped_is_never_started_or_paused(self):
        self.policy.status()["restore_pending"] = True
        self.policy.release()
        self.assertEqual(self.policy.status(), IDLE)
        self.probe.assert_not_called()
        self.probe.return_value = False
        self.policy.acquire()
        self.probe.return_value = True
        self.policy.acquire()
        self.policy.release()
        self.policy.release()
        self.probe.assert_called_once_with()
        self.request.assert_not_called()

    def test_waits_for_each_transition_and_restores_exactly_once(self):
        self.probe.side_effect = [True, True, False, False, False, True, False]
        self.policy.acquire()
        self.policy.acquire()
        self.assertEqual(self.policy.status(), {"restore_pending": True, "error": None})
        self.policy.release()
        self.policy.release()
        self.assertEqual(self.policy.status(), IDLE)
        self.policy.acquire()  # 下一轮重新判断初始状态。
        self.policy.release()
        self.assertEqual(self.sleep.call_count, 2)
        self.assertEqual(self.request.call_args_list, [call("stop_app"), call("start_app")])

    def test_external_restart_does_not_get_another_start(self):
        self.probe.side_effect = [True, False, True]
        self.policy.acquire()
        self.policy.release()
        self.request.assert_called_once_with("stop_app")
        self.assertEqual(self.policy.status(), IDLE)

    def test_unreadable_initial_state_never_calls_manager(self):
        for value in (PermissionError(), None):
            self.probe.side_effect = [value]
            with self.assertRaisesRegex(RuntimeError, "probe_failed"):
                self.policy.acquire()
            self.policy.release()
            self.assertFalse(self.policy.status()["restore_pending"])
            self.request.assert_not_called()

    def test_success_reply_without_stop_times_out_and_does_not_own_later_stop(self):
        with self.assertRaisesRegex(RuntimeError, "stop_app_timeout"):
            self.policy.acquire()
        self.assertEqual(self.sleep.call_count, 30)
        self.probe.return_value = False
        self.policy.release()
        self.request.assert_called_once_with("stop_app")
        self.assertFalse(self.policy.status()["restore_pending"])

    def test_failed_reply_after_actual_stop_still_requires_release(self):
        for response in (TimeoutError(), {"status": "error"}, "success", {}):
            with self.subTest(response=response):
                self.request.reset_mock()
                self.request.side_effect = [response, SUCCESS]
                self.probe.side_effect = [True, True, False, False, True]
                with self.assertRaisesRegex(RuntimeError, "stop_app_failed"):
                    self.policy.acquire()
                self.assertTrue(self.policy.status()["restore_pending"])
                self.assertTrue(self.policy.status()["error"])
                with self.assertRaisesRegex(RuntimeError, "restore_pending"):
                    self.policy.acquire()
                self.policy.release()
                self.assertEqual(self.request.call_args_list, [call("stop_app"), call("start_app")])
                self.assertEqual(self.policy.status(), IDLE)

    def test_lost_probe_after_request_keeps_recovery_available(self):
        self.probe.side_effect = [True, OSError(), PermissionError(), False, True]
        with self.assertRaisesRegex(RuntimeError, "probe_failed"):
            self.policy.acquire()
        with self.assertRaisesRegex(RuntimeError, "probe_failed"):
            self.policy.release()
        self.request.assert_called_once_with("stop_app")
        self.assertTrue(self.policy.status()["restore_pending"])
        self.policy.release()
        self.assertEqual(self.policy.status(), IDLE)

    def test_restore_timeout_retries_only_on_explicit_release(self):
        self.probe.side_effect = [True, False]
        self.policy.acquire()
        self.probe.side_effect = None
        self.probe.return_value = False
        with self.assertRaisesRegex(RuntimeError, "start_app_timeout"):
            self.policy.release()
        self.assertTrue(self.policy.status()["restore_pending"])
        with self.assertRaisesRegex(RuntimeError, "restore_pending"):
            self.policy.acquire()
        self.probe.side_effect = [False, True]
        self.policy.release()
        self.assertEqual(self.request.call_args_list, [call("stop_app"), call("start_app"), call("start_app")])
        self.assertEqual(self.policy.status(), IDLE)

    def test_lost_start_response_does_not_repeat_an_effective_start(self):
        self.request.side_effect = [SUCCESS, TimeoutError()]
        self.probe.side_effect = [True, False, False, True, True]
        self.policy.acquire()
        with self.assertRaisesRegex(RuntimeError, "start_app_failed"):
            self.policy.release()
        self.policy.release()
        self.assertEqual(self.request.call_args_list, [call("stop_app"), call("start_app")])
        self.assertEqual(self.policy.status(), IDLE)

    def test_proc_scan_uses_only_the_exact_basename_of_argv_zero(self):
        proc = Mock()
        proc.iterdir.return_value = [Path("/proc/self")] + [Path("/proc") / str(i) for i in range(1, 7)]
        for last, expected in [(b"", False), (b"humanoid_policy", True),
                               (b"/adu/bin/humanoid_policy\0--flag", True)]:
            with patch.object(Path, "read_bytes", autospec=True, side_effect=[
                FileNotFoundError(), ProcessLookupError(), b"/bin/bash\0humanoid_policy\0",
                b"humanoid_policy_helper\0", b"/bin/other_humanoid_policy\0", last,
            ]) as read:
                self.assertIs(_policy_running(proc), expected)
                self.assertEqual(read.call_args_list[0], call(Path("/proc/1/cmdline")))
        with patch.object(Path, "read_bytes", side_effect=PermissionError):
            with self.assertRaises(PermissionError):
                _policy_running(proc)

    @patch("teleop_policy.HTTPConnection")
    def test_default_manager_is_loopback_only_and_rejects_redirects(self, connection):
        client = connection.return_value
        response = client.getresponse.return_value
        response.status = 200
        response.read.return_value = b'{"message":"stop APP success","status":"success"}'
        policy = HumanoidPolicy(probe=Mock(side_effect=[True, False, False, True]), sleep=self.sleep)
        connection.assert_not_called()
        policy.acquire()
        policy.release()
        self.assertEqual(connection.call_args_list, [call("127.0.0.1", 50080, timeout=2)] * 2)
        self.assertEqual(client.request.call_args_list, [
            call("POST", "/json/" + action, body=b'{"app_name":"humanoid_policy"}',
                 headers={"Content-Type": "application/json"}) for action in ("stop_app", "start_app")
        ])
        for status, body in [(302, b'{"status":"success"}'), (200, b'not json'),
                             (200, b'{"status":"success"}' + b' ' * 8192)]:
            response.status = status
            response.read.return_value = body
            with self.assertRaisesRegex(RuntimeError, "stop_app_failed"):
                HumanoidPolicy(probe=self.probe, sleep=self.sleep).acquire()
        self.assertEqual(client.request.call_count, 5)
        self.assertEqual(client.close.call_count, 5)


if __name__ == "__main__":
    unittest.main()
