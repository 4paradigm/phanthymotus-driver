"""Native speech contract and concurrent vendor RPCs, without ROS or hardware."""
import importlib.util
import multiprocessing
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
from tts import DOMAIN, NativeTtsCard, SERVICES, SpeechAction, TtsSession


def common(code=0, status=1):
    return NS(header=NS(code=code), status=NS(value=status), message="vendor reply")


def request(action):
    return (NS(header=NS(header=NS(stamp=None)), tts_req=NS(priority_level=NS(value=0)))
            if action == "speak" else NS(header=NS(header=NS(stamp=None))) if action == "interrupt"
            else NS(request=NS(header=NS(stamp=None))))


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
        self.assertEqual(schema["x-hooks"]["on_notify"], {"action": "speak"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_speak"], {"action": "interrupt"})
        self.assertEqual(set(schema["properties"]["action"]["enum"]), set(SERVICES))
        self.assertNotIn("voice", schema["properties"])
        self.assertEqual(schema["x-completion"]["actions"], ["speak"])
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
        self.assertIsNone(card.dispatch("unknown", {}))

    def test_card_stop_does_not_wait_for_rpc_or_revive_it_on_restart(self):
        entered, result = threading.Event(), []
        link = Mock()
        link.mp = multiprocessing.get_context("spawn")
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
        result[0]["action_id"].report.completion[0].close()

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

    def test_missing_completion_publisher_prevents_untrackable_playback(self):
        self.node.count_publishers.return_value = 0
        self.begin()
        self.clients["speak"].call_async.assert_not_called()
        self.session.pending["r1"]["until"] = 0
        self.session.tick()
        self.assertFalse(self.sent[-1][2]["execution_uncertain"])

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

    def tracked(self, trace="owned"):
        receiver, writer = multiprocessing.Pipe(duplex=False)
        self.addCleanup(receiver.close)
        self.addCleanup(writer.close)
        self.session.handle(trace, ("speak", {"text": "test", "_trace": trace,
                            "_completion": writer}), time.monotonic() + 13)
        self.session.tick()
        return receiver

    def status(self, trace="owned", value=3, domain=DOMAIN):
        self.session.observe(NS(trace_id=trace, domain=domain, tts_status=NS(value=value), error_message=""))

    def test_only_matching_vendor_terminal_state_completes_speech_once(self):
        receiver = self.tracked()
        for trace, domain, value in [("other", DOMAIN, 3), ("owned", "other", 3),
                                     *(('owned', DOMAIN, i) for i in (0, 1, 2, 6, 7))]:
            self.status(trace, value, domain)
            self.assertFalse(receiver.poll())
        self.status()
        self.assertEqual(receiver.recv()["state"], "completed")
        self.status()
        self.assertNotIn("owned", self.session.playing)

    def test_stop_error_and_missing_state_never_report_completed(self):
        for code, expected in ((4, "stopped"), (5, "failed")):
            receiver = self.tracked(str(code))
            self.status(str(code), code)
            self.assertEqual(receiver.recv()["state"], expected)
        receiver = self.tracked("timeout")
        self.session.playing["timeout"] = (self.session.playing["timeout"][0], 0)
        self.session.tick()
        self.assertEqual(receiver.recv()["state"], "failed")
        receiver = self.tracked("shutdown")
        self.session.close()
        self.assertEqual(receiver.recv()["state"], "failed")

    def test_acceptance_is_not_completion_and_uncertain_rpc_keeps_tracking(self):
        receiver = self.tracked()
        item = self.session.pending["owned"]
        item["future"].set_result(response("speak"))  # wrong trace -> uncertain, still tracked
        self.session.tick()
        self.assertEqual(self.sent[-1][2]["error"], "trace_mismatch")
        self.assertFalse(receiver.poll())
        self.status()
        self.assertEqual(receiver.recv()["state"], "completed")

    def test_interrupt_stops_only_owned_traces_and_waits_for_status(self):
        receiver = self.tracked()
        self.session.handle("stop", ("interrupt", {}), time.monotonic() + 13)
        self.session.tick()
        client = self.clients["interrupt"]
        self.assertEqual(client.call_async.call_args.args[0].trace_id, "owned")
        self.session.pending["stop"]["future"].set_result(NS(header=common()))
        self.session.tick()
        self.assertEqual(self.sent[-1][2]["state"], "stop_requested")
        self.assertFalse(receiver.poll())
        self.status(value=4)
        self.assertEqual(receiver.recv()["state"], "stopped")
        self.session.handle("again", ("interrupt", {}), time.monotonic() + 13)
        self.assertEqual(self.sent[-1][2]["state"], "idle")
        client.call_async.assert_called_once()

    def test_interrupt_removes_unsent_speech_instead_of_replaying_later(self):
        self.clients["speak"].service_is_ready.return_value = False
        receiver = self.tracked()
        self.session.handle("stop", ("interrupt", {}), time.monotonic() + 13)
        self.clients["speak"].service_is_ready.return_value = True
        self.session.tick()
        self.clients["speak"].call_async.assert_not_called()
        self.assertEqual(receiver.recv()["state"], "failed")

    def test_acp_uses_existing_reporter_only_after_mcp_response(self):
        link = Mock(mp=multiprocessing.get_context("spawn"))
        writer = []
        def accept(kind, payload, timeout, cancelled):
            writer.append(payload[1]["_completion"])
            return {"ret": 0, "accepted": True}
        link.request.side_effect = accept
        card = NativeTtsCard(link)
        with patch("acp.Thread") as thread:
            result = card.dispatch("speak", {"text": "test"})
            self.assertIsInstance(result["action_id"], SpeechAction)
            thread.assert_not_called()
            card.response_sent(result["action_id"])
            self.assertEqual(thread.call_args.kwargs["args"][2:], ("tts", "speak"))
            result["action_id"].report.completion[0].close()


if __name__ == "__main__":
    unittest.main()
