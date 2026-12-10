"""Native speech contract and concurrent vendor RPCs, without ROS or hardware."""
import importlib.util
import sys
import threading
import time
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import ANY, Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from common.vendor_runtime import DriverBundle
from tts import NativeTtsCard, SERVICES, TtsSession


def common(code=0, status=1):
    return NS(header=NS(code=code), status=NS(value=status), message="vendor reply")


def request(action):
    return (NS(header=NS(header=NS(stamp=None)), tts_req=NS(priority_level=NS(value=0)))
            if action == "speak" else NS(request=NS(header=NS(stamp=None))))


def response(action, volume=30, success=True):
    if action == "speak":
        return NS(header=common(status=0), tts_resp=NS(is_success=success,
                  error_message="" if success else "rejected", trace_id="vendor-trace"))
    return NS(response=common(), audio_volume=volume)


class TtsTest(unittest.TestCase):
    def setUp(self):
        self.node, self.sent = Mock(), []
        self.clients = {a: Mock() for a in SERVICES}
        self.node.create_client.side_effect = lambda typ, name: self.clients[typ.action]
        self.kinds = {a: NS(action=a, Request=lambda a=a: request(a)) for a in SERVICES}
        for client in self.clients.values():
            client.service_is_ready.return_value = True
            client.call_async.side_effect = lambda _: Future()
        self.session = TtsSession(self.node, self.sent.append, self.kinds)

    def begin(self, action="speak", args=None, rid="r1"):
        if args is None:
            args = {"text": "第一句"} if action == "speak" else {"volume": 40}
        self.session.handle(rid, (action, args), time.monotonic() + 13)
        self.session.tick()
        return self.session.pending[rid]

    def test_schema_validation_and_no_hardware_on_lifecycle(self):
        link = Mock()
        card = NativeTtsCard(link)
        bundle = DriverBundle([card])
        schema = bundle.get_all_tools()[0]["inputSchema"]
        self.assertEqual(schema["x-resource"], "mouth")
        self.assertEqual(schema["x-hooks"], {"on_notify": {"action": "speak"}})
        self.assertEqual(set(schema["properties"]["action"]["enum"]), set(SERVICES))
        self.assertNotIn("voice", schema["properties"])
        self.assertNotIn("x-completion", schema)
        self.assertFalse(schema["properties"]["interrupt"]["default"])
        for action, args in [("speak", {"text": t}) for t in (None, "", "  ", [], "a" * 4097)] + [
                ("speak", {"text": "x", "interrupt": v}) for v in (1, "true", None)] + [
                ("set_volume", {"volume": v}) for v in (True, -1, 101, 30.5, "40")]:
            with self.subTest(action=action, args=args), self.assertRaises(ValueError):
                card.dispatch(action, args)
        self.assertEqual(card.dispatch("start", {}), {"state": "ready"})
        self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(card.dispatch("speak", {"text": "x"})["error"], "stopped")
        link.request.assert_not_called()
        link.close.assert_not_called()
        link.cancel.assert_not_called()
        self.assertIsNone(card.dispatch("interrupt", {}))  # SDK has no standalone stop service.

    def test_card_stop_does_not_wait_for_rpc_or_revive_it_on_restart(self):
        entered, result = threading.Event(), []
        link = Mock()
        def wait(kind, payload, timeout, cancelled):
            entered.set()
            self.assertTrue(cancelled.wait(1))
            return {"state": "unknown", "message": "cancelled after send"}
        link.request.side_effect = wait
        card = NativeTtsCard(link)
        original = card._cancelled
        thread = threading.Thread(target=lambda: result.append(card.dispatch("speak", {"text": "x"})))
        thread.start()
        self.assertTrue(entered.wait(1))
        begin = time.monotonic()
        card.stop()
        self.assertLess(time.monotonic() - begin, .2)
        card.start()
        self.assertTrue(original.is_set())
        self.assertIsNot(original, card._cancelled)
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertTrue(result[0]["execution_uncertain"])

    def test_bundle_uses_the_existing_vendor_link(self):
        spec = importlib.util.spec_from_file_location("q1_entry", Path(__file__).resolve().parents[1] / "main.py")
        entry = importlib.util.module_from_spec(spec)
        # Battery's ROS Node is image-only; this test checks entry-point wiring.
        with patch.dict(sys.modules, {"battery": NS(BatteryCard=Mock())}):
            spec.loader.exec_module(entry)
        with patch.object(entry, "VendorLink") as link, patch.object(entry, "BatteryCard") as battery, \
                patch.object(entry, "PresetPosturesCard") as postures, \
                patch.object(entry, "LocoStateCard") as state, patch.object(entry, "LocoCard") as loco, \
                patch.object(entry.MicCard, "from_ros") as mic:
            ros = Mock()
            cards = entry.build_plugins({"ros": {"robot_domain_id": 93}}, "test", ros)
            link.assert_called_once_with(93, target=ANY)
            target = link.call_args.kwargs["target"]
            self.assertIs(target.func, entry.run_link)
            self.assertEqual(target.keywords, {"loco_state_output": state.return_value.samples, "locomotion": True})
            battery.assert_called_once_with("test", ros, link.return_value)
            postures.assert_called_once_with(link.return_value)
            self.assertIs(cards[3].link, link.return_value)
            self.assertIs(cards[0], state.return_value)
            loco.assert_called_once_with(link.return_value)
            mic.assert_called_once()
            link.return_value.request.assert_not_called()

    def test_cleanup_failure_still_replies_without_retry(self):
        item = self.begin()
        self.clients["speak"].remove_pending_request.side_effect = RuntimeError("client closed")
        item["until"] = 0
        self.session.tick()
        self.assertEqual(self.sent[-1][2]["error"], "cleanup_error")
        self.assertTrue(self.sent[-1][2]["execution_uncertain"])
        self.assertFalse(self.session.pending)

    def test_new_speech_can_preempt_while_previous_reply_is_pending(self):
        first = self.begin()
        second = self.begin(args={"text": "第二句", "interrupt": True}, rid="r2")
        requests = [call.args[0] for call in self.clients["speak"].call_async.call_args_list]
        self.assertFalse(first["future"].done())
        self.assertEqual([r.tts_req.is_interrupted for r in requests], [False, True])
        self.assertEqual([r.tts_req.priority_level.value for r in requests], [6, 6])
        self.assertTrue(all(r.tts_req.priority_weight == 0 for r in requests))
        self.assertNotEqual(requests[0].tts_req.trace_id, requests[1].tts_req.trace_id)
        second["future"].set_result(response("speak"))
        self.session.tick()
        self.assertEqual(self.sent[0][:2], ("reply", "r2"))
        self.assertTrue(self.sent[0][2]["accepted"])
        self.assertEqual(self.sent[0][2]["completion_level"], "vendor_acceptance")
        self.assertEqual(self.sent[0][2]["trace_id"], "vendor-trace")
        self.assertIn("r1", self.session.pending)

    def test_volume_envelopes_and_readback(self):
        for action in ("get_volume", "set_volume"):
            with self.subTest(action=action):
                item = self.begin(action)
                req = self.clients[action].call_async.call_args.args[0]
                self.assertIs(req.request.header.stamp, self.node.get_clock().now().to_msg())
                if action == "set_volume":
                    self.assertEqual(req.audio_volume, 40)
                item["future"].set_result(response(action, 40))
                self.session.tick()
                self.assertEqual(self.sent[-1][2], {"ret": 0, "volume": 40})

    def test_discovery_timeout_sends_nothing_and_never_retries(self):
        self.clients["speak"].service_is_ready.return_value = False
        item = self.begin()
        item["until"] = 0
        self.session.tick()
        self.assertFalse(self.sent[-1][2]["execution_uncertain"])
        self.clients["speak"].call_async.assert_not_called()
        self.session.tick()
        self.assertEqual(len(self.sent), 1)

    def test_response_timeout_cleans_future_without_resending(self):
        item = self.begin()
        future = item["future"]
        item["until"] = 0
        self.session.tick()
        self.assertTrue(self.sent[-1][2]["execution_uncertain"])
        self.assertTrue(future.cancelled())
        self.clients["speak"].remove_pending_request.assert_called_once_with(future)
        self.session.tick()
        self.clients["speak"].call_async.assert_called_once()

    def test_cancel_unsent_and_sent_are_not_hardware_stop_confirmations(self):
        for ready in (False, True):
            with self.subTest(ready=ready):
                self.clients["speak"].service_is_ready.return_value = ready
                self.begin()
                self.session.cancel("r1")
                self.assertEqual(self.sent[-1][2]["execution_uncertain"], ready)
                self.assertEqual(self.sent[-1][2]["ret"], 1)
                self.assertFalse(self.session.pending)

    def test_rejection_inconsistent_status_volume_and_empty_response(self):
        result = TtsSession.result
        self.assertFalse(result("speak", {}, response("speak", success=False))["execution_uncertain"])
        reply = response("speak")
        reply.header.header.code = 1
        self.assertTrue(result("speak", {}, reply)["execution_uncertain"])
        self.assertTrue(result("set_volume", {"volume": 40}, response("set_volume", 30))["execution_uncertain"])
        self.assertEqual(result("get_volume", {}, response("get_volume", 101))["error"], "volume_not_applied")
        self.assertEqual(result("speak", {}, None)["error"], "empty_response")

    def test_call_exception_is_uncertain_and_not_retried(self):
        self.clients["speak"].call_async.side_effect = RuntimeError("lost during send")
        self.session.handle("r1", ("speak", {"text": "x"}), time.monotonic() + 10)
        self.session.tick()
        self.session.tick()
        self.assertTrue(self.sent[-1][2]["execution_uncertain"])
        self.clients["speak"].call_async.assert_called_once()


if __name__ == "__main__":
    unittest.main()
