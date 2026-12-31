"""avatar_screen: what reaches the screen, over the real HTTP/SSE server."""

from __future__ import annotations

import base64
import json
import pathlib
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from test_remote_screen import _http_request, _mcp_rpc, _OfficeServerHarness  # noqa: E402

import avatar_screen  # noqa: E402

SID = "scr_test01"


class FakeTap:
    """Stands in for the ROS subscriptions: the test plays the publisher."""

    def __init__(self, topics, on_audio, on_text) -> None:
        self.topics, self.on_audio, self.on_text = topics, on_audio, on_text
        self.running = False

    def start(self) -> None:
        self.running = True

    def stop(self) -> None:
        self.running = False

    def status(self):
        return {topic: "" for topic in self.topics}, ""


class AvatarScreenTest(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.server = _OfficeServerHarness(tmp.name)
        self.addCleanup(self.server.close)
        self.hub = self.server.screen_plugin.hub
        self.card = next(p for p in self.server.plugins if p.PREFIX == "avatar_screen")
        self.taps: list[FakeTap] = []
        self.card._tap_factory = lambda *a: self.taps.append(FakeTap(*a)) or self.taps[-1]

    def pc(self) -> None:
        """A paired PC whose browser opens and closes as it is told."""
        agent = self.hub.register_pc_agent(name="tv", screen_id=SID, code="ABCD2345", platform="test")
        self.entry = self.hub._screens[SID]
        self.entry.paired = True
        self.hub.set_selected_screen_id(SID)
        self.events: list[dict] = []
        self.opened = 0
        self.viewer = None
        stop = threading.Event()

        def browser() -> None:
            while not stop.is_set():
                reply = self.hub.poll_pc_agent(SID, agent["agent_token"], timeout_s=0.05)
                command = (reply.get("command") or {}).get("cmd")
                if command == "open":
                    self.opened += 1
                    _, self.viewer, hello = self.hub.attach_sse(SID, self.entry.display_token)
                    self.events.append(hello)
                elif command == "close":
                    self.close_browser(wait=False)
                while self.viewer is not None and not self.viewer.empty():
                    self.events.append(self.viewer.get_nowait())

        thread = threading.Thread(target=browser, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 3)
        self.addCleanup(stop.set)

    def close_browser(self, *, wait: bool = True) -> None:
        if wait:
            # attach_sse marks the screen connected before returning self.viewer.
            self.wait_for(lambda: self.viewer is not None)
        viewer, self.viewer = self.viewer, None
        if viewer is not None:
            self.hub.detach_sse(self.entry, viewer)

    def wait_for(self, check, seconds: float = 5.0):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            value = check()
            if value:
                return value
            time.sleep(0.02)
        self.fail("timed out")

    def relayed(self, count: int) -> list[dict]:
        """The first `count` conversation events the screen received."""
        def received():
            return [{k: v for k, v in e.items() if k != "type"} for e in list(self.events) if e["type"] == "avatar"]
        return self.wait_for(lambda: received() if len(received()) >= count else None)

    def scene(self) -> str | None:
        return (self.entry.current_scene or {}).get("kind")

    def start(self, **args) -> dict:
        return self.card.dispatch("start", args or {"input_topics": ["/tts/audio", "/mic/asr"]})

    def start_on_screen(self, **args) -> FakeTap:
        self.pc()
        self.start(**args)
        self.wait_for(lambda: self.scene() == "avatar" and self.entry.state == "connected")
        return self.taps[-1]

    # ── What agent-core sees ──────────────────────────────────────────────────

    def test_hooks_are_declared_but_not_offered_to_the_model(self) -> None:
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["action"]["enum"], ["show_item", "hide_item"])
        self.assertNotIn("hook_id", schema["properties"])
        for hook in ("on_hearing", "on_kws_wakeup", "on_thinking", "on_speaking", "on_idle", "on_error"):
            self.assertEqual(schema["x-hooks"][hook], {"action": "agent_state", "params": {"hook_id": hook}})

    def test_info_reports_every_wired_topic(self) -> None:
        # agent-core compares this with the canvas wiring to find dropped inputs.
        self.assertEqual([t["format"] for t in self.card.dispatch("info")["topic_in"]], ["audio/pcm-16k", "data/json"])
        info = self.start()
        self.assertEqual(info["state"], "running")
        self.assertEqual([t["topic"] for t in info["topic_in"]], ["/tts/audio", "/mic/asr"])

    def test_start_without_a_screen_is_a_warning_not_an_error(self) -> None:
        # An error state would roll back the whole canvas.
        info = self.start()
        self.assertEqual(info["state"], "running")
        self.assertIn("大屏还没打开", info["warning"])

    def test_one_wired_input_is_enough(self) -> None:
        self.start(input_topic="/tts/audio", instance_id="x")
        self.assertEqual(self.taps[-1].topics, ["/tts/audio"])

    # ── Conversation ──────────────────────────────────────────────────────────

    def test_conversation_reaches_the_screen_in_order(self) -> None:
        tap = self.start_on_screen()
        tap.on_text(json.dumps({"text": "【唤醒】", "wake_only": True}))
        tap.on_text(json.dumps({"text": "来一杯拿铁", "kws_triggered": True}))
        self.card.dispatch("agent_state", {"hook_id": "on_thinking"})
        self.card.dispatch("agent_state", {"hook_id": "on_speaking", "text": "好的，马上做。"})
        tap.on_audio(b"\x01\x02" * 1600)
        tap.on_audio(avatar_screen.AUDIO_EOF_MAGIC)
        self.card.dispatch("agent_state", {"hook_id": "on_idle"})
        self.assertEqual(self.relayed(7), [
            {"event": "wake"},
            {"event": "user", "text": "来一杯拿铁"},
            {"event": "thinking"},
            {"event": "speaking", "text": "好的，马上做。"},
            {"event": "audio", "pcm": base64.b64encode(b"\x01\x02" * 1600).decode()},
            {"event": "audio_end"},
            {"event": "idle"},
        ])

    def test_unreadable_transcripts_are_ignored(self) -> None:
        tap = self.start_on_screen()
        for raw in ("not json", "[]", '{"text": ""}', '{"text": null}', "{}"):
            tap.on_text(raw)
        tap.on_text('{"text": "你好"}')
        self.assertEqual(self.relayed(1), [{"event": "user", "text": "你好"}])

    def test_hooks_do_nothing_while_the_card_is_stopped(self) -> None:
        self.assertEqual(self.card.dispatch("agent_state", {"hook_id": "on_thinking"}), {"state": "idle"})
        self.assertEqual(self.card.dispatch("agent_state", {"hook_id": "nope"})["code"], "bad_hook")

    # ── Sharing the screen with remote_screen ─────────────────────────────────

    def test_cast_content_covers_the_avatar_and_clear_brings_it_back(self) -> None:
        tap = self.start_on_screen()
        self.assertTrue(self.server.screen_plugin.dispatch("show_text", {"title": "十分钟后回来"})["ok"])
        tap.on_text('{"text": "听不到"}')
        self.assertFalse(self.card.dispatch("show_item", {"title": "拿铁"})["on_screen"])
        self.assertEqual(self.scene(), "text")
        self.server.screen_plugin.dispatch("clear", {})
        self.assertEqual(self.scene(), "avatar")
        self.assertEqual(self.entry.current_scene["item"]["title"], "拿铁")
        tap.on_text('{"text": "听到了"}')
        self.assertEqual(self.relayed(1), [{"event": "user", "text": "听到了"}])

    def test_reopens_after_the_browser_died_but_not_after_disconnect(self) -> None:
        self.addCleanup(setattr, avatar_screen, "RETRY_S", avatar_screen.RETRY_S)
        avatar_screen.RETRY_S = 0.1
        self.start_on_screen()
        self.close_browser()
        self.wait_for(lambda: self.opened == 2 and self.scene() == "avatar")
        self.assertFalse(self.server.screen_plugin.dispatch("disconnect", {"screen_id": "typo"})["ok"])
        self.assertFalse(self.hub.closed_on_request())
        self.server.screen_plugin.dispatch("disconnect", {})
        time.sleep(0.6)
        self.assertEqual(self.opened, 2)
        self.assertTrue(self.server.screen_plugin.dispatch("connect", {})["browser_ready"])
        self.assertEqual(self.scene(), "avatar")

    def test_a_disconnect_right_after_opening_is_respected(self) -> None:
        self.addCleanup(setattr, avatar_screen, "RETRY_S", avatar_screen.RETRY_S)
        avatar_screen.RETRY_S = 0.4
        self.start_on_screen()
        self.server.screen_plugin.dispatch("disconnect", {})   # before the card looked again
        time.sleep(1.0)
        self.assertEqual((self.opened, self.entry.state), (1, "standby"))

    def test_stop_closes_the_screen_only_if_the_avatar_is_on_it(self) -> None:
        tap = self.start_on_screen()
        self.server.screen_plugin.dispatch("show_text", {"title": "通知"})
        self.card.dispatch("stop")
        self.assertFalse(tap.running)
        self.assertEqual((self.scene(), self.entry.state), ("text", "connected"))
        self.server.screen_plugin.dispatch("clear", {})
        self.assertEqual(self.scene(), "ready")
        self.start()
        self.assertEqual((self.scene(), self.opened), ("avatar", 1))
        self.card.dispatch("stop")
        self.assertEqual(self.entry.state, "standby")

    # ── Settings and items ────────────────────────────────────────────────────

    def test_settings_redraw_the_screen(self) -> None:
        self.start_on_screen()
        self.assertEqual(self.card.dispatch("config", {
            "title": "你好",
            "items": [{"title": "拿铁", "image_url": "https://example.com/latte.png", "note": "热"}, {"title": "美式"}],
            "mouth_delay_ms": "250", "play_sound": True,
        }), {"status": "ok"})
        scene = self.entry.current_scene
        self.assertEqual((scene["title"], scene["mouth_delay_ms"], scene["play_sound"]), ("你好", 250, True))
        self.assertEqual(scene["items"], [
            {"title": "拿铁", "image_url": "https://example.com/latte.png", "note": "热"},
            {"title": "美式", "image_url": "", "note": ""},
        ])

    def test_bad_settings_are_refused_and_change_nothing(self) -> None:
        before = dict(self.card._cfg)
        too_many = [{"title": f"item{i}"} for i in range(avatar_screen.MAX_ITEMS + 1)]
        bad_cases = (
            {"items": [{"image_url": "https://example.com/a.png"}]},
            {"items": [{"title": "拿铁", "image_url": "file:///etc/passwd"}]},
            {"items": ["拿铁"]},
            {"items": "拿铁 | https://example.com/a.png | 热"},
            {"items": too_many},
            {"mouth_delay_ms": "快"},
        )
        for bad in bad_cases:
            self.assertEqual(self.card.dispatch("config", {"title": "x", **bad})["status"], "error")
        self.assertEqual(self.card._cfg, before)

    def test_forty_items_with_long_urls_reach_the_screen_intact(self) -> None:
        self.start_on_screen()
        pad = "a" * 40
        urls = [f"https://cdn.example.com/menu/drinks/2026/item_{i:02d}_{pad}.png" for i in range(40)]
        raw = [{"title": f"饮品{i}", "image_url": url, "note": "热"} for i, url in enumerate(urls)]
        self.assertGreater(len(json.dumps(raw, ensure_ascii=False)), 2000)
        self.assertEqual(self.card.dispatch("config", {"items": raw}), {"status": "ok"})
        items = self.entry.current_scene["items"]
        self.assertEqual(len(items), 40)
        self.assertEqual([item["image_url"] for item in items], urls)
        before = dict(self.card._cfg)
        over = raw + [{"title": "饮品40", "image_url": "https://cdn.example.com/extra.png", "note": "冰"}]
        self.assertEqual(self.card.dispatch("config", {"items": over})["code"], "bad_items")
        self.assertEqual(self.card._cfg, before)

    def test_config_schema_has_no_textarea(self) -> None:
        props = self.card.get_tool()["configSchema"]["properties"]
        self.assertEqual(props["items"]["type"], "array")
        for prop in props.values():
            self.assertNotEqual(prop.get("format"), "textarea")

    def test_items_need_a_title_and_a_web_picture(self) -> None:
        self.assertEqual(self.card.dispatch("show_item", {"title": "拿铁"})["code"], "card_stopped")
        self.start_on_screen()
        self.assertEqual(self.card.dispatch("show_item", {})["code"], "title_required")
        self.assertEqual(self.card.dispatch("show_item", {"title": "x", "image_url": "javascript:1"})["code"], "invalid_url")
        self.assertTrue(self.card.dispatch("show_item", {"title": "拿铁", "note": "热"})["on_screen"])
        self.card.dispatch("hide_item")
        self.assertEqual(self.relayed(2), [
            {"event": "item", "item": {"title": "拿铁", "note": "热", "image_url": ""}},
            {"event": "item", "item": None},
        ])

    # ── Payment & Order Overlay (PR #1100 x-hooks) ────────────────────────────

    def test_order_overlay_hooks_stream_qr_mask_and_auto_clear(self) -> None:
        # 1. Declared via x-hooks ONLY — never exposed as an LLM action; carries unguessable _hook_token
        schema = self.card.get_tool()["inputSchema"]
        self.assertNotIn("order_overlay", schema["properties"]["action"]["enum"])
        upd_hook = schema["x-hooks"]["on_order_updated"]
        cls_hook = schema["x-hooks"]["on_order_closed"]
        self.assertEqual(upd_hook["action"], "order_overlay")
        self.assertEqual(upd_hook["params"]["hook_id"], "on_order_updated")
        hook_token = upd_hook["params"].get("_hook_token")
        self.assertIsInstance(hook_token, str)
        self.assertGreaterEqual(len(hook_token), 24)
        self.assertEqual(cls_hook, {"action": "order_overlay", "params": {"hook_id": "on_order_closed", "_hook_token": hook_token}})

        # 2. Missing or forged _hook_token rejected (driver-side belt against LLM forgery)
        self.assertEqual(
            self.card.dispatch("order_overlay", {"hook_id": "on_order_updated", "order_id": "ord_1"})["code"],
            "unauthorized_hook",
        )
        self.assertEqual(
            self.card.dispatch("order_overlay", {"hook_id": "on_order_updated", "_hook_token": "forged", "order_id": "ord_1"})["code"],
            "unauthorized_hook",
        )

        # 3. Safe no-op when stopped; bad hook rejected when token is valid
        self.assertEqual(
            self.card.dispatch("order_overlay", {"hook_id": "on_order_updated", "_hook_token": hook_token, "order_id": "ord_1"}),
            {"state": "idle"},
        )
        self.assertEqual(self.card.dispatch("order_overlay", {"hook_id": "bad", "_hook_token": hook_token})["code"], "bad_hook")

        # 4. Active screen receives AWAITING_PAYMENT QR -> PENDING_CHANGE_CONFIRM mask -> FULFILLED auto-clear
        self.addCleanup(setattr, avatar_screen, "_TERMINAL_ORDER_HOLD_S", dict(avatar_screen._TERMINAL_ORDER_HOLD_S))
        avatar_screen._TERMINAL_ORDER_HOLD_S = {**avatar_screen._TERMINAL_ORDER_HOLD_S, "FULFILLED": 0.12}
        self.start_on_screen()

        res1 = self.card.dispatch("order_overlay", {
            "hook_id": "on_order_updated",
            "_hook_token": hook_token,
            "order_id": "ord_tv_01",
            "display_code": "A01",
            "merchant_name": "Phanthy 智能咖啡吧",
            "status": "AWAITING_PAYMENT",
            "is_mock": False,
            "total_fen": 1800,
            "paid_fen": 0,
            "refunded_fen": 0,
            "expires_at": time.time() + 180,
            "items": [{"item_key": "item_0", "name": "冰美式", "qty": 1, "subtotal_fen": 1800, "fulfill_status": "PENDING"}],
            "payment": {"out_trade_no": "pm_1", "qr_code_url": "weixin://wxpay/bizpayurl?pr=test1", "provider_label": "微信支付", "expires_at": time.time() + 180},
        })
        self.assertEqual(res1["status"], "AWAITING_PAYMENT")
        self.assertTrue(res1["on_screen"])
        # Persisted into home scene so TV browser reload/reconnect restores QR card
        self.assertEqual(self.entry.current_scene["order"]["payment"]["qr_code_url"], "weixin://wxpay/bizpayurl?pr=test1")

        # Voice modify / cancel mask
        self.card.dispatch("order_overlay", {
            "hook_id": "on_order_updated",
            "_hook_token": hook_token,
            "order_id": "ord_tv_01",
            "display_code": "A01",
            "merchant_name": "Phanthy 智能咖啡吧",
            "status": "PENDING_CHANGE_CONFIRM",
            "total_fen": 1800,
            "items": [{"item_key": "item_0", "name": "冰美式", "qty": 1, "subtotal_fen": 1800}],
            "payment": {"out_trade_no": "pm_1", "qr_code_url": "weixin://wxpay/bizpayurl?pr=test1", "expires_at": time.time() + 180},
            "pending_change": {"change_type": "CANCEL", "summary_text": "取消订单 A01（冰美式×1，¥18.00）", "expires_at": time.time() + 30},
        })

        # Terminal FULFILLED triggers auto-clear back to None
        self.card.dispatch("order_overlay", {
            "hook_id": "on_order_updated",
            "_hook_token": hook_token,
            "order_id": "ord_tv_01",
            "display_code": "A01",
            "merchant_name": "Phanthy 智能咖啡吧",
            "status": "FULFILLED",
            "total_fen": 1800,
            "paid_fen": 1800,
            "items": [{"item_key": "item_0", "name": "冰美式", "qty": 1, "subtotal_fen": 1800, "fulfill_status": "SUCCEEDED"}],
        })
        evts = self.relayed(4)
        self.assertEqual(evts[0]["event"], "order")
        self.assertEqual(evts[0]["order"]["status"], "AWAITING_PAYMENT")
        self.assertEqual(evts[1]["order"]["status"], "PENDING_CHANGE_CONFIRM")
        self.assertIn("取消订单 A01", evts[1]["order"]["pending_change"]["summary_text"])
        self.assertEqual(evts[2]["order"]["status"], "FULFILLED")
        self.assertIsNone(evts[3]["order"])
        self.assertIsNone(self.entry.current_scene["order"])

    def test_order_overlay_filters_by_order_tools_and_rejects_unsafe_qr_url(self) -> None:
        self.start_on_screen()
        hook_token = self.card.get_tool()["inputSchema"]["x-hooks"]["on_order_updated"]["params"]["_hook_token"]

        # Configure TV to only display orders from qarmbot-armcafe / coffee_maker
        cfg_bad = self.card.dispatch("config", {"order_tools": "coffee_maker"})
        self.assertEqual(cfg_bad["code"], "bad_order_tools")
        self.assertEqual(self.card.dispatch("config", {"order_tools": ["coffee_maker"]})["status"], "ok")

        # 1. Order from another room's device is ignored
        ignored = self.card.dispatch("order_overlay", {
            "hook_id": "on_order_updated",
            "_hook_token": hook_token,
            "order_id": "ord_other_room",
            "mcp_id": "vending-hall-b",
            "tool_name": "snack_vending",
            "display_code": "B02",
            "status": "AWAITING_PAYMENT",
            "total_fen": 500,
            "payment": {"qr_code_url": "https://pay.example.com/qr/b02"},
        })
        self.assertTrue(ignored.get("ignored"))
        self.assertEqual(ignored.get("reason"), "filtered_order_source")
        self.assertIsNone(self.entry.current_scene["order"])

        # 2. Unsafe QR URLs (javascript:, file:, or mockpay:// when is_mock=False) are rejected
        for bad_url, is_mock in (
            ("javascript:alert(1)", False),
            ("file:///etc/passwd", False),
            ("mockpay://ord_1/pay", False),
            ("https://pay.example.com/a b", False),
        ):
            res_bad = self.card.dispatch("order_overlay", {
                "hook_id": "on_order_updated",
                "_hook_token": hook_token,
                "order_id": "ord_bad_qr",
                "mcp_id": "qarmbot-armcafe",
                "tool_name": "coffee_maker",
                "status": "AWAITING_PAYMENT",
                "is_mock": is_mock,
                "total_fen": 1800,
                "payment": {"qr_code_url": bad_url},
            })
            self.assertEqual(res_bad["code"], "bad_order", f"expected bad_order for {bad_url!r}")

        # 3. Matching device with valid https / mockpay (when is_mock=True) succeeds
        ok_mock = self.card.dispatch("order_overlay", {
            "hook_id": "on_order_updated",
            "_hook_token": hook_token,
            "order_id": "ord_ok_1",
            "mcp_id": "qarmbot-armcafe",
            "tool_name": "coffee_maker",
            "display_code": "A09",
            "status": "AWAITING_PAYMENT",
            "is_mock": True,
            "total_fen": 1800,
            "payment": {"qr_code_url": "mockpay://ord_ok_1/test"},
        })
        self.assertEqual(ok_mock["status"], "AWAITING_PAYMENT")
        self.assertEqual(self.entry.current_scene["order"]["order_id"], "ord_ok_1")

    # ── HTTP ──────────────────────────────────────────────────────────────────

    def test_page_files_are_served_and_nothing_else(self) -> None:
        for name, kind in (("index.html", "text/html"), ("main.js", "text/javascript"),
                           ("qrcode.js", "text/javascript"),
                           ("vendor/three.min.js", "text/javascript"), ("img/motus.svg", "image/svg+xml")):
            status, headers, body = _http_request(self.server.port, "GET", f"/screen/avatar/{name}")
            self.assertEqual((status, bool(body)), (200, True), name)
            self.assertTrue(headers["content-type"].startswith(kind), name)
        for name in ("", "../stage.html", "..%2fstage.html", "../../device.py", "vendor/three.LICENSE", "nope.js"):
            self.assertEqual(_http_request(self.server.port, "GET", f"/screen/avatar/{name}")[0], 404, name)

    def test_reachable_over_mcp(self) -> None:
        _, reply = _mcp_rpc(self.server.port, "tools/list")
        self.assertIn("avatar_screen", [t["name"] for t in reply["result"]["tools"]])
        _, reply = _mcp_rpc(self.server.port, "tools/call",
                            {"name": "avatar_screen", "arguments": {"action": "info"}})
        self.assertEqual(json.loads(reply["result"]["content"][0]["text"])["state"], "idle")

        # Non-loopback LAN clients MUST be denied POST /mcp (even tools/list) so _hook_token
        # and local-only tools are never exposed across the office LAN.
        handler_cls = self.server.server.RequestHandlerClass
        sent: list[tuple[int, dict]] = []
        fake = object.__new__(handler_cls)
        fake.path = "/mcp"
        fake.client_address = ("192.168.1.99", 54321)
        fake.headers = {}
        fake.close_connection = False
        fake.send_json = lambda status, payload: sent.append((status, payload))
        fake.do_POST()
        self.assertEqual(len(sent), 1)
        self.assertEqual(sent[0][0], 403)
        self.assertIn("loopback", sent[0][1]["error"]["message"])


class _FakeNode:
    """The ROS graph as the card sees it; publishers appear when the test says so."""

    graph: dict[str, list[str]] = {}
    subscriptions: dict[str, tuple] = {}

    def __init__(self, name, *, context) -> None:
        pass

    def get_topic_names_and_types(self):
        return list(self.graph.items())

    def create_subscription(self, kind, topic, callback, qos) -> None:
        assert topic not in self.subscriptions, "subscribed twice"
        self.subscriptions[topic] = (kind, callback)

    def destroy_node(self) -> None:
        pass


class ConversationTapTest(unittest.TestCase):
    def setUp(self) -> None:
        _FakeNode.graph, _FakeNode.subscriptions = {}, {}
        self.audio_type, self.text_type = type("AudioChunk", (), {}), type("String", (), {})
        module = lambda **names: types.SimpleNamespace(**names)
        self.modules = {
            "rclpy": module(init=lambda **_: None),
            "rclpy.context": module(Context=mock.MagicMock),
            "rclpy.node": module(Node=_FakeNode),
            "rclpy.executors": module(SingleThreadedExecutor=lambda context: mock.MagicMock(
                spin_once=lambda timeout_sec: time.sleep(0.01))),
            "rclpy.qos": mock.MagicMock(),
            "audio_msgs": module(), "audio_msgs.msg": module(AudioChunk=self.audio_type),
            "std_msgs": module(), "std_msgs.msg": module(String=self.text_type),
        }

    def test_inputs_are_told_apart_by_type_whatever_their_order(self) -> None:
        heard, read = [], []
        with mock.patch.dict(sys.modules, self.modules):
            tap = avatar_screen.ConversationTap(["/mic/asr", "/tts/audio"], heard.append, read.append)
            _FakeNode.graph = {"/tts/audio": ["audio_msgs/msg/AudioChunk"], "/other": ["std_msgs/msg/String"]}
            tap.start()
            self.addCleanup(tap.stop)
            time.sleep(0.3)
            self.assertEqual(tap.status(), ({"/mic/asr": "", "/tts/audio": "audio/pcm-16k"}, ""))
            _FakeNode.graph["/mic/asr"] = ["std_msgs/msg/String"]   # its publisher starts later
            deadline = time.monotonic() + 3
            while len(_FakeNode.subscriptions) < 2 and time.monotonic() < deadline:
                time.sleep(0.02)
            time.sleep(0.05)
            self.assertEqual(tap.status()[0], {"/mic/asr": "data/json", "/tts/audio": "audio/pcm-16k"})
            subs = _FakeNode.subscriptions
            self.assertEqual({t: k for t, (k, _) in subs.items()},
                             {"/tts/audio": self.audio_type, "/mic/asr": self.text_type})
            subs["/tts/audio"][1](types.SimpleNamespace(data=[1, 2]))
            subs["/mic/asr"][1](types.SimpleNamespace(data="{}"))
            self.assertEqual((heard, read), ([b"\x01\x02"], ["{}"]))

    def test_missing_ros_is_reported_not_raised(self) -> None:
        with mock.patch.dict(sys.modules, {"rclpy": None}):
            tap = avatar_screen.ConversationTap(["/a"], print, print)
            tap.start()
            tap._thread.join(2)
        self.assertIn("ROS 2 is not available", tap.status()[1])
        tap.stop()

    def test_sanitize_order_view_image_url_qr_mode_and_loopback_peer_guard(self) -> None:
        # 1. Valid HTTPS PNG QR image_url passes through cleanly
        ok_view = avatar_screen.sanitize_order_view({
            "order_id": "ord_img_1",
            "status": "AWAITING_PAYMENT",
            "total_fen": 1200,
            "payment": {
                "out_trade_no": "pm_img_1",
                "qr_code_url": "https://coffee.qarmbot.cn/api/order/place/qrcode/u1/qrcode.png",
                "qr_render_mode": "image_url",
            },
        })
        self.assertIsNotNone(ok_view)
        self.assertEqual(ok_view["payment"]["qr_render_mode"], "image_url")
        # Non-HTTPS image_url is rejected Fail-Closed
        bad_view = avatar_screen.sanitize_order_view({
            "order_id": "ord_img_2",
            "status": "AWAITING_PAYMENT",
            "total_fen": 1200,
            "payment": {
                "out_trade_no": "pm_img_2",
                "qr_code_url": "http://evil.example/qr.png",
                "qr_render_mode": "image_url",
            },
        })
        self.assertIsNone(bad_view)

        # 2. screen_http._is_loopback_peer handles IPv4, IPv6, IPv4-mapped IPv6, LAN, and garbage cleanly
        import screen_http as _sh
        handler_cls = _sh.make_office_handler(lambda: None, lambda: None, "office", "phanthy/office")
        self.assertTrue(handler_cls._is_loopback_peer("127.0.0.1"))
        self.assertTrue(handler_cls._is_loopback_peer("::1"))
        self.assertTrue(handler_cls._is_loopback_peer("::ffff:127.0.0.1"))
        self.assertFalse(handler_cls._is_loopback_peer("192.168.1.50"))
        self.assertFalse(handler_cls._is_loopback_peer("not-an-ip"))

        # 3. on_order_closed enforces the same order_tools source filter as on_order_updated
        hub = mock.MagicMock()
        hub.get_screen.return_value = None
        plug = avatar_screen.AvatarScreenPlugin({"order_tools": ["armcafe/coffee_maker"]}, hub)
        plug._stop.clear()
        plug._order = {"order_id": "ord_1", "status": "AWAITING_PAYMENT"}
        ignored = plug._order_overlay({
            "_hook_token": plug._hook_token,
            "hook_id": "on_order_closed",
            "order_id": "ord_1",
            "status": "CANCELLED",
            "mcp_id": "other_room",
            "tool_name": "vending",
        })
        self.assertTrue(ignored.get("ignored"))
        self.assertEqual(ignored.get("reason"), "filtered_order_source")
        self.assertEqual(plug._order["status"], "AWAITING_PAYMENT")

        # 3b. on_order_closed omitting mcp_id/tool_name falls back to current displayed order's source
        plug._order = {"order_id": "ord_2", "status": "AWAITING_PAYMENT", "mcp_id": "armcafe", "tool_name": "coffee_maker"}
        closed_ok = plug._order_overlay({
            "_hook_token": plug._hook_token,
            "hook_id": "on_order_closed",
            "order_id": "ord_2",
            "status": "CANCELLED",
        })
        self.assertEqual(closed_ok.get("status"), "CANCELLED")
        plug._order = {"order_id": "ord_3", "status": "AWAITING_PAYMENT", "mcp_id": "other_room", "tool_name": "vending"}
        closed_ignored = plug._order_overlay({
            "_hook_token": plug._hook_token,
            "hook_id": "on_order_closed",
            "order_id": "ord_3",
            "status": "CANCELLED",
        })
        self.assertTrue(closed_ignored.get("ignored"))
        self.assertEqual(closed_ignored.get("reason"), "filtered_order_source")

        # 4. Restart rotates _hook_token: stale pre-restart token is rejected, refreshed token succeeds
        old_token = plug._hook_token
        restarted = avatar_screen.AvatarScreenPlugin({"order_tools": ["armcafe/coffee_maker"]}, hub)
        restarted._stop.clear()
        self.assertNotEqual(old_token, restarted._hook_token)
        stale_res = restarted._order_overlay({
            "_hook_token": old_token,
            "hook_id": "on_order_updated",
            "order_id": "ord_rot_1",
            "status": "AWAITING_PAYMENT",
            "total_fen": 1200,
            "mcp_id": "armcafe",
            "tool_name": "coffee_maker",
        })
        self.assertEqual(stale_res.get("code"), "unauthorized_hook")
        fresh_res = restarted._order_overlay({
            "_hook_token": restarted._hook_token,
            "hook_id": "on_order_updated",
            "order_id": "ord_rot_1",
            "status": "AWAITING_PAYMENT",
            "total_fen": 1200,
            "mcp_id": "armcafe",
            "tool_name": "coffee_maker",
        })
        self.assertEqual(fresh_res.get("order_id"), "ord_rot_1")


if __name__ == "__main__":
    unittest.main()
