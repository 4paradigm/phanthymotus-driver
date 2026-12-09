import json
import sqlite3
import tempfile
import unittest
import urllib.error
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, redirect_stdout
from io import StringIO
from pathlib import Path
from threading import Event
from unittest.mock import Mock

from common.vendor_runtime import DriverBundle
from primebot.q1_frontdesk_notify import main
from primebot.q1_frontdesk_notify.notify import FeishuConfig, FrontDeskNotify

CASE_ID = "Q1-TEST-0001"
LOGIN = {"code": 0, "tenant_access_token": "test-token"}
DELIVERED = {"code": 0, "data": {"message_id": "test-message"}}


class FrontDeskNotifyTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.db = Path(temp.name) / "notifications.db"
        self.config = FeishuConfig("cli_test", "test-app-secret", "oc_test")
        self.post = Mock(side_effect=[LOGIN, DELIVERED])
        self.card = FrontDeskNotify(self.config, self.db, self.post)
        self.card.start()
        self.bundle = DriverBundle([self.card])

    def notify(self, case_id=CASE_ID):
        return self.bundle.dispatch("frontdesk_notify", {"action": "notify", "case_id": case_id})

    def test_card_contract_and_readiness(self):
        definition, = self.bundle.get_all_tools()
        self.assertEqual(main.DRIVER_ID, "primebot-q1-frontdesk-notify")
        self.assertEqual(definition["type"], "actuator")
        self.assertEqual(definition["inputSchema"]["x-action-params"]["notify"]["params"], ["case_id"])
        self.assertEqual(self.bundle.dispatch("frontdesk_notify", {"action": "info"}), {"state": "ready"})
        self.post.assert_not_called()

    def test_stop_action_and_bundle_shutdown(self):
        self.assertIsNone(self.card.stop())
        self.assertEqual(self.bundle.dispatch("frontdesk_notify", {"action": "stop"}), {"state": "idle"})
        with redirect_stdout(StringIO()) as log:
            self.bundle.stop_all()
        self.assertNotIn("stop failed", log.getvalue())
        self.post.assert_not_called()

    def test_sends_test_notice_and_deduplicates_after_restart(self):
        result = self.notify()
        self.assertEqual((result["status"], result["message_id"]), ("sent", "test-message"))
        delivery = self.post.call_args
        self.assertEqual(delivery.args[0], "/im/v1/messages?receive_id_type=chat_id")
        self.assertEqual(delivery.args[1]["receive_id"], "oc_test")
        text = json.loads(delivery.args[1]["content"])["text"]
        self.assertIn(CASE_ID, text)
        self.assertIn("无需到场", text)
        restarted = FrontDeskNotify(self.config, self.db, self.post)
        restarted.start()
        self.assertEqual(restarted.dispatch("notify", {"case_id": CASE_ID}), {**result, "duplicate": True})
        self.assertEqual(self.post.call_count, 2)

    def test_invalid_and_unconfigured_requests_do_not_call_feishu(self):
        self.assertEqual(self.notify("invalid!")["reason"], "invalid_case_id")
        card = FrontDeskNotify(FeishuConfig.from_env({}), self.db, self.post)
        self.assertEqual(card.dispatch("info", {}), {"state": "unconfigured"})
        self.assertEqual(card.dispatch("notify", {"case_id": CASE_ID})["reason"], "unconfigured")
        self.post.assert_not_called()

    def test_timeout_leaves_uncertain_delivery_without_retry(self):
        self.post.side_effect = [LOGIN, TimeoutError("timeout")]
        self.assertEqual(self.notify()["status"], "unknown")
        self.assertTrue(self.notify()["duplicate"])
        self.assertEqual(self.post.call_count, 2)

    def test_feishu_rejection_is_recorded_without_retry(self):
        self.post.side_effect = [LOGIN, urllib.error.HTTPError("https://open.feishu.cn", 403, "denied", {}, None)]
        self.assertEqual(self.notify()["status"], "failed")
        self.assertTrue(self.notify()["duplicate"])
        self.assertEqual(self.post.call_count, 2)

    def test_authentication_failure_can_retry(self):
        self.post.side_effect = [{"code": 1}, LOGIN, DELIVERED]
        self.assertEqual(self.notify()["reason"], "feishu_authentication_failed")
        self.assertEqual(self.notify()["status"], "sent")

    def test_concurrent_duplicate_cannot_send_while_first_call_is_in_flight(self):
        in_flight = Event()
        release = Event()

        def post(path, *args):
            if path.startswith("/auth/"):
                return LOGIN
            in_flight.set()
            if not release.wait(3):
                raise TimeoutError("test send did not resume")
            return DELIVERED

        self.post.side_effect = post
        with ThreadPoolExecutor() as pool:
            first = pool.submit(self.notify)
            try:
                self.assertTrue(in_flight.wait(3))
                duplicate = pool.submit(self.notify).result(timeout=3)
                self.assertEqual((duplicate["status"], duplicate["duplicate"]), ("unknown", True))
            finally:
                release.set()
            self.assertEqual(first.result(timeout=3)["status"], "sent")
        self.assertEqual(self.post.call_count, 2)

    def test_pending_row_left_by_older_service_is_preserved(self):
        with closing(sqlite3.connect(self.db)) as db, db:
            db.execute("INSERT INTO notifications VALUES (?, 'sending', NULL)", (CASE_ID,))
        duplicate = self.notify()
        self.assertEqual((duplicate["status"], duplicate["duplicate"]), ("unknown", True))
        self.post.assert_not_called()
