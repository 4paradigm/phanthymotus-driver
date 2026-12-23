"""Offline screen-media contracts; no robot or vendor ROS installation required."""
import base64
from contextlib import nullcontext
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import os
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, Mock, patch
from urllib.error import HTTPError
from urllib.request import urlopen

from PIL import Image
import yaml

Q1 = Path(__file__).resolve().parents[1]
ROOT = Q1.parents[1]
for path in (Q1, ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from expression import ExpressionCard
from screen_media import FONT_PATH, ScreenMediaCard, TemporaryImages, render_drawing, render_image, render_text
from screen_player import ScreenPlayer, interpret_response, playback_spec, screen_worker

FONT = next((str(p) for p in (Path(FONT_PATH), Path("C:/Windows/Fonts/msyh.ttc")) if p.exists()),
            "DejaVuSans.ttf")


def as_image(data):
    return Image.open(BytesIO(data))


class ScreenMediaTests(unittest.TestCase):
    def setUp(self):
        environment = patch.dict(os.environ)
        environment.start()
        self.addCleanup(environment.stop)
        for name in ("Q1_ROBOT_IP", "Q1_SCREEN_IMAGE_HOST", "Q1_SCREEN_IMAGE_PORT", "Q1_SCREEN_MODE",
                     "Q1_SCREEN_EFFECTS"):
            os.environ.pop(name, None)
        config = {"image_host": "127.0.0.1", "image_port": 0, "font_path": FONT}
        self.media = ScreenMediaCard.from_config(93, config)
        self.expression = ExpressionCard(self.media.screen)
        self.addCleanup(self.expression.stop)
        self.addCleanup(self.media.stop)
        self.screen = self.media.screen
        self.screen._request = Mock(return_value={"state": "accepted", "accepted": True,
                                                  "request_sent": True, "playback_completed": None})

    def test_image_file_video_and_reset_specs(self):
        for path in ("/opt/image.PNG", "https://example.test/image.png?rev=2", "http://example.test/image"):
            spec = playback_spec("show_image", {"path": path})
            self.assertEqual(spec, {"type":"image", "file_paths":[path], "emotion_ids":[],
                                    "priority":0, "loop_count":1})
        for count in (0, 1, 3, 2147483647):
            spec = playback_spec("play_video", {"path":"/opt/demo.mp4", "loop_count":count})
            self.assertEqual((spec["type"], spec["file_paths"], spec["loop_count"]),
                             ("file", ["/opt/demo.mp4"], count))
        self.assertEqual(playback_spec("play_video", {"path":"/opt/demo.mp4"})["loop_count"], 1)
        self.assertEqual(playback_spec("reset", {})["emotion_ids"], [3001])

    def test_inputs_rejected_before_transport(self):
        for action, args in (
            ("show_image", {"path":"relative.png"}),
            ("show_image", {"path":"/opt/demo.mp4"}),
            ("show_image", {"path":"https://"}),
            ("show_image", {"path":"file:///opt/demo.png"}),
            ("show_image", {"path":"http://user:pass@example.test/a.png"}),
            ("play_video", {"path":"https://example.test/demo.mp4"}),
            ("play_video", {"path":"/opt/demo.mp4","loop_count":-1}),
            ("play_video", {"path":"/opt/demo.mp4","loop_count":True}),
            ("play_video", {"path":"/opt/demo.mp4","loop_count":2147483648}),
            ("draw", {"drawing":'{}'}),
            ("draw", {"drawing":'[{"type":"line","points":[[0,0],[800,0]]}]'}),
            ("draw", {"drawing":'[{"type":"unknown"}]'}),
            ("show_text", {"text":"hello","font_size":0}),
            ("show_drawing", {"image_base64":"invalid"}),
        ):
            with self.subTest(action=action, args=args):
                self.assertEqual(self.media.dispatch(action,args)["state"], "error")
        self.screen._request.assert_not_called()

    def test_native_image_rejects_untrusted_sources_before_download_or_playback(self):
        self.media.dispatch("show_image", {"path": "/opt/demo.png"})
        self.screen._request.reset_mock()
        with patch("screen_fetch.subprocess.run") as download:
            for allowed, path in (
                ("", "https://media.example.test/a.png"),
                ("https://media.example.test", "https://media.example.test:8443/a.png"),
                ("https://media.example.test", "http://media.example.test/a.png"),
                ("", "//media.example.test/a.png"),
            ):
                with self.subTest(path=path), patch.dict(os.environ, Q1_SCREEN_IMAGE_ORIGINS=allowed):
                    result = self.media.dispatch("show_image", {"path": path})
                    self.assertFalse(result["request_sent"])
                    self.assertFalse(result["accepted"])
            download.assert_not_called()
        self.assertIsNone(self.media.images.server)
        self.screen._request.assert_not_called()
        last = self.media.dispatch("info", {})["last_request"]
        self.assertEqual((last["action"], last["state"]), ("show_image", "error"))

    def test_native_image_serves_only_rendered_png_for_allowed_url(self):
        source = TemporaryImages({"image_host": "127.0.0.1", "image_port": 0})
        self.addCleanup(source.stop)
        raw = BytesIO()
        Image.new("RGB", (20, 20), "red").save(raw, format="PNG")
        url = source.publish(raw.getvalue())
        with patch.dict(os.environ, Q1_SCREEN_IMAGE_ORIGINS=url.rsplit("/", 1)[0]):
            result = self.media.dispatch("show_image", {"path": url})
        self.assertTrue(result["accepted"])
        action, args = self.screen._request.call_args.args
        self.assertEqual(action, "show_image")
        self.assertNotEqual(args["path"], url)
        with urlopen(args["path"], timeout=2) as response:
            image = as_image(response.read())
            self.assertEqual((image.format, image.size), ("PNG", (800, 480)))
            self.assertEqual(image.getpixel((400, 240)), (255, 0, 0))

    def test_all_shapes_and_text_render(self):
        items = [
            {"type":"line","points":[[10,10],[100,10]],"color":"red"},
            {"type":"polyline","points":[[50,80],[100,80],[100,100]],"color":"white"},
            {"type":"rectangle","start":[150,10],"end":[250,100],"fill":"#00ff00"},
            {"type":"circle","center":[350,60],"radius":40,"fill":"blue"},
            {"type":"arrow","points":[[400,80],[550,80]],"color":"yellow"},
            {"type":"text","position":[10,200],"text":"启元 Q1","font_size":48},
        ]
        image = as_image(render_drawing({"drawing":json.dumps(items)}, FONT))
        self.assertEqual(image.size,(800,480))
        for p, expected in (((50,10),(255,0,0)), ((100,90),(255,255,255)),
                            ((200,50),(0,255,0)), ((350,60),(0,0,255)),
                            ((500,80),(255,255,0))):
            self.assertEqual(image.getpixel(p), expected)
        self.assertIsNotNone(image.crop((0,200,350,300)).getbbox())
        text = as_image(render_text({"text":"欢迎参观\nWelcome","font_size":60}, FONT))
        self.assertEqual(text.size,(800,480))
        self.assertIsNotNone(text.getbbox())
        self.assertIsNone(as_image(render_drawing({"drawing":"[]"}, FONT)).getbbox())

    def test_pen_tap_and_line_caps_match_round_canvas_brush(self):
        tap = {"type": "polyline", "points": [[100, 100], [100, 100]], "width": 40}
        image = as_image(render_drawing({"drawing": json.dumps([tap])}, FONT))
        self.assertEqual(image.getbbox(), (80, 80, 120, 120))
        line = {"type": "line", "points": [[100, 100], [200, 100]], "width": 20}
        image = as_image(render_drawing({"drawing": json.dumps([line])}, FONT))
        left, top, right, bottom = image.getbbox()
        self.assertEqual((left, right), (90, 210))
        self.assertIn(top, (90, 91))
        self.assertIn(bottom, (110, 111))

    def test_accepts_drawn_image_and_fits_screen(self):
        buffer = BytesIO()
        Image.new("RGBA",(100,100),(255,0,0,128)).save(buffer, format="PNG")
        supplied = base64.b64encode(buffer.getvalue()).decode()
        image = as_image(render_image({"image_base64":supplied}))
        self.assertEqual(image.size,(800,480))
        self.assertEqual(image.getpixel((400,240)), (128,0,0))
        self.assertEqual(image.getpixel((0,0)), (0,0,0))
        reply = self.media.dispatch("show_drawing", {"image_base64":supplied})
        self.assertEqual(reply["requested_action"], "show_drawing")
        path = self.screen._request.call_args.args[1]["path"]
        with urlopen(path, timeout=2) as response:
            self.assertEqual(response.headers["Content-Type"],"image/png")
            self.assertEqual(as_image(response.read()).getpixel((400,240)), (128,0,0))

    def test_generated_image_can_be_fetched_and_switches_are_unique(self):
        action = {"drawing":'[{"type":"line","points":[[0,0],[20,20]]}]'}
        self.media.dispatch("draw", action)
        first = self.screen._request.call_args.args[1]["path"]
        self.media.dispatch("show_text", {"text":"Q1"})
        second = self.screen._request.call_args.args[1]["path"]
        self.assertNotEqual(first, second)
        for url in (first, second):
            with urlopen(url, timeout=2) as response:
                self.assertEqual(response.headers["Cache-Control"], "no-store")
                self.assertEqual(as_image(response.read()).size, (800,480))
        with self.assertRaises(HTTPError) as error:
            urlopen(first.rsplit("/",1)[0]+"/private.txt", timeout=2)
        self.assertEqual(error.exception.code,404)
        self.assertEqual(self.media.dispatch("info", {})["last_request"]["action"],"show_text")

    def test_screen_cards_share_lock_but_keep_independent_request_histories(self):
        self.assertIs(self.screen, self.expression.screen)
        with self.expression.screen.lock:
            for result in (self.media.dispatch("reset", {}), self.media.dispatch("draw", {"drawing":"[]"}),
                           self.media.dispatch("info", {})):
                self.assertEqual(result["state"], "busy")
                self.assertIs(result["busy"], True)
                self.assertIs(result["request_sent"], False)
            self.assertIsNone(self.media.images.server)
        self.screen._request.assert_not_called()

        def while_media_is_preparing(_):
            result = self.expression.dispatch("play", {"emotion": "happy"})
            self.assertEqual(result["state"], "busy")
            self.assertIs(result["request_sent"], False)
            return "http://fixture.invalid/drawing.png"

        self.media.images.publish = while_media_is_preparing
        self.assertTrue(self.media.dispatch("draw", {"drawing": "[]"})["accepted"])
        self.screen._request.assert_called_once()
        self.screen._request.reset_mock()
        self.assertTrue(self.expression.dispatch("play", {"emotion": "happy"})["accepted"])
        self.screen._request.assert_called_once_with("play", {"emotion": "happy"})
        last = self.media.dispatch("info", {})["last_request"]
        self.assertEqual((last["card"], last["action"]), ("screen_media", "draw"))
        self.media.dispatch("reset", {})
        self.screen._request.assert_called_with("reset", {})
        self.assertIsNone(self.media.dispatch("info", {})["playback_completed"])

    def test_media_info_is_read_only_and_independent_of_expression(self):
        media_info = self.media.dispatch("info", {})
        self.assertFalse(media_info["busy"])
        self.assertIsNone(media_info["last_request"])
        self.assertIsNone(media_info["playback_completed"])
        self.assertIsNone(self.media.images.server)

        self.media.dispatch("play_video", {"path": "/opt/demo.mp4", "loop_count": 3})
        last_request = self.screen.last_request.copy()
        self.screen._request.reset_mock()
        self.assertEqual(self.media.dispatch("info", {})["last_request"], last_request)
        self.assertEqual(self.screen.last_request, last_request)
        self.screen._request.assert_called_once_with("info", {})

    def test_admission_vs_playback_completion(self):
        spec = playback_spec("play_video", {"path":"/opt/demo.mp4","loop_count":3})
        for code, status, accepted in ((0,1,True),(1,1,False),(0,2,False)):
            result = interpret_response(code,status,"",spec)
            self.assertIs(result["accepted"],accepted)
            self.assertIsNone(result["playback_completed"])
            self.assertEqual(result["loop_count"],3)
            self.assertNotIn("Q1_SCREEN_MODE", result["message"])

    def test_only_rejected_images_add_a_compatibility_hint_to_the_vendor_message(self):
        spec = playback_spec("show_image", {"path": "/opt/demo.png"})
        result = interpret_response(5, 2, "文件无法读取", spec, reason=38)
        self.assertIn("文件无法读取", result["message"])
        self.assertIn("Q1_SCREEN_MODE=mp4", result["message"])
        self.assertEqual(interpret_response(0, 1, "已受理", spec)["message"], "已受理")

    def _serve(self, handler):
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        threading.Thread(target=server.serve_forever, args=(.05,), daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return f"http://127.0.0.1:{server.server_port}"

    def _mcp(self):
        from common.vendor_runtime import DriverBundle, make_handler
        bundle = DriverBundle([self.expression, self.media])
        url = self._serve(make_handler(lambda: bundle, "fixture", "fixture"))

        def mcp(method, params):
            data = json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params}).encode()
            with urlopen(url + "/mcp", data=data, timeout=2) as response:
                return json.load(response)["result"]

        def call(arguments):
            result = mcp("tools/call", {"name": "screen_media", "arguments": arguments})
            return json.loads(result["content"][0]["text"])

        return mcp, call

    def test_card_registration_and_workbench_contract(self):
        mcp, call = self._mcp()
        definitions = {tool["name"]: tool for tool in mcp("tools/list", {})["tools"]}
        self.assertEqual(set(definitions), {"expression", "screen_media"})
        schema = definitions["screen_media"]["inputSchema"]
        self.assertEqual(set(schema["x-completion"]["actions"]), {"show_text", "draw", "show_image", "show_drawing"})
        self.assertIn("action_id", schema["x-action-params"]["info"]["params"])
        self.assertIn('points', schema['properties']['drawing']['description'])
        self.assertIn('radius', schema['properties']['drawing']['description'])
        spec = schema["x-workbench"]
        page = call({"action": spec["entry"]})
        self.assertEqual(page["protocol"],spec["protocol"])
        self.assertIn("pointerdown",page["html"])
        self.assertIn("draw",spec["actions"])
        self.assertIn("info",spec["actions"])
        self.assertIn("stop",spec["actions"])
        self.assertNotIn("start", spec["actions"])
        self.assertTrue({"start", "stop"}.isdisjoint(schema["x-action-params"]))
        self.assertTrue(set(spec["actions"]).issubset(schema["properties"]["action"]["enum"]))
        self.assertEqual(call({"action": "stop"})["state"], "idle")
        self.screen._request.assert_not_called()
        self.assertTrue(call({"action": "show_image", "path": "/opt/demo.png"})["accepted"])
        self.screen._request.assert_called_with("show_image", {"path":"/opt/demo.png","_tool_name":"screen_media"})
        registered = yaml.safe_load((Q1/"driver.yaml").read_text(encoding="utf-8"))["cards"]
        self.assertIn({"name":"screen_media","type":"actuator"}, registered)
        docker = (Q1/"Dockerfile").read_text()
        for name in ("screen_media.py", "screen_media.html", "python3-pil", "fonts-wqy-microhei"):
            self.assertIn(name,docker)

    def test_slow_submission_over_mcp_posts_one_correlated_acp_receipt(self):
        posts, posted, release = [], threading.Event(), threading.Event()

        class Core(BaseHTTPRequestHandler):
            def do_POST(self):
                event = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                posts.append((self.path, event))
                self.send_response(200)
                self.end_headers()
                self.wfile.write(json.dumps({"ok": True, "action_id": event["action_id"]}).encode())
                posted.set()

        os.environ["AGENT_CORE_URL"] = self._serve(Core)
        _, call = self._mcp()
        reply = dict(self.screen._request.return_value, request_id=18)
        self.screen._request.side_effect = lambda *_: reply if release.wait(5) else {}
        try:
            with patch("screen_media.SYNC_WAIT", .05):
                pending = call({"action": "show_image", "path": "/opt/demo.png"})
            token = pending["action_id"]
            self.assertEqual(pending["state"], "pending")
            self.assertIsNone(pending["accepted"])
            self.assertEqual(call({"action": "info", "action_id": token}), pending)
            self.assertEqual(call({"action": "reset"})["state"], "busy")
            self.assertFalse(posts)
        finally:
            release.set()
        self.assertTrue(posted.wait(4))
        self.screen.last_request = {"action": "on_idle"}
        self.assertEqual(call({"action": "info", "action_id": token}),
                         dict(reply, action_id=token, requested_action="show_image"))
        (path, event), = posts
        self.assertEqual(path, "/api/acp/complete")
        self.assertEqual((event["tool"], event["action_id"], event["status"]),
                         ("screen_media", token, "completed"))
        self.assertEqual(event["result"], dict(reply, requested_action="show_image"))
        self.screen._request.assert_called_once()

    def run_worker(self, future, action="play_video", path="/opt/demo.mp4", events=None):
        spec_args = {"path": path, "loop_count": 3}
        command = {"id": 123, "action": action, "spec": None if action == "info" else playback_spec(action, spec_args)}
        stopping = threading.Event()
        channel = MagicMock()
        channel.poll.return_value = True
        channel.recv.return_value = command
        channel.send.side_effect = lambda response: stopping.set()
        request = NS(header=NS(header=NS(stamp=None)))
        client = Mock()
        client.service_is_ready.return_value = True
        client.call_async.return_value = future
        node = Mock()
        node.create_client.return_value = client
        fake_rclpy = Mock()
        play_emotion = NS(Request=lambda:request)
        with patch.dict(sys.modules, {"rclpy":fake_rclpy,
                                     "sdk_network":NS(vendor_node=lambda *args, **kwargs: nullcontext(node)),
                                     "aimdk_msgs.srv":NS(PlayEmotion=play_emotion)}):
            screen_worker(93, channel, stopping, events)
        return request, channel.send.call_args.args[0], client

    def test_broken_optional_speech_observer_does_not_disable_expression(self):
        future = Mock()
        future.done.return_value = True
        future.result.return_value = NS(header=NS(header=NS(code=0), status=NS(value=1, reason=0), message=""))
        with patch("screen_speech.NativeSpeech", side_effect=RuntimeError("sensitive")), patch("builtins.print") as log:
            request, result, client = self.run_worker(future, "reset", events=Mock())
            _, info, _ = self.run_worker(future, "info", events=Mock())
        self.assertEqual(request.emotion_ids, [3001])
        self.assertTrue(result["accepted"])
        self.assertTrue(info["service_ready"])
        self.assertEqual(info["native_speech_error"], "RuntimeError")
        self.assertNotIn("sensitive", str(log.call_args_list))
        client.call_async.assert_called_once_with(request)

    def test_worker_populates_vendor_request(self):
        future = Mock()
        future.done.return_value = True
        future.result.return_value = NS(header=NS(header=NS(code=0),status=NS(value=1, reason=0),message=""))
        request, response, client = self.run_worker(future)
        self.assertEqual(request.type,"file")
        self.assertEqual(request.file_paths,["/opt/demo.mp4"])
        self.assertEqual(request.emotion_ids,[])
        self.assertEqual(request.priority,0)
        self.assertEqual(request.loop_count,3)
        self.assertEqual(response["id"],123)
        self.assertTrue(response["accepted"])
        self.assertEqual(response["response_reason"], 0)
        client.call_async.assert_called_once_with(request)

    def test_image_rejection_keeps_vendor_reason_separate_from_code(self):
        future = Mock()
        future.done.return_value = True
        future.result.return_value = NS(header=NS(header=NS(code=5), status=NS(value=2, reason=26), message=""))
        request, response, client = self.run_worker(future, "show_image", "http://127.0.0.1/test.png")
        self.assertEqual(request.type, "image")
        self.assertEqual(response["state"], "rejected")
        self.assertEqual(response["response_code"], 5)
        self.assertEqual(response["response_status"], 2)
        self.assertEqual(response["response_reason"], 26)
        self.assertIn("Q1_SCREEN_MODE=mp4", response["message"])
        self.assertIn("SFTP", response["message"])
        self.assertFalse(response["accepted"])
        self.assertIsNone(response["playback_completed"])
        client.call_async.assert_called_once_with(request)

    def test_worker_timeout_is_unknown_and_not_retried(self):
        future = Mock()
        future.done.return_value = False
        with patch("screen_player.CALL_TIMEOUT", 0):
            request, response, client = self.run_worker(future)
        self.assertEqual(response["state"], "unknown")
        self.assertIsNone(response["accepted"])
        self.assertIsNone(response["playback_completed"])
        self.assertTrue(response["request_sent"])
        client.call_async.assert_called_once_with(request)
        future.cancel.assert_called_once()
        client.remove_pending_request.assert_called_once_with(future)

    def test_transport_sends_only_sdk_fields_and_correlates_response(self):
        screen = self.screen
        args = {"path": "/opt/demo.png", "image_base64": "x" * 100000}
        with patch.object(screen.worker, "is_alive", return_value=True), \
                patch.object(screen, "channel") as channel:
            channel.poll.return_value = True
            channel.recv.return_value = {"state": "accepted", "id": 1}
            screen._request = ScreenPlayer._request.__get__(screen)
            result = self.media.dispatch("show_image", args)
            channel.send.assert_called_once_with({"id": 1, "action": "show_image",
                                                  "spec": playback_spec("show_image", args)})
        self.assertEqual(result["request_id"], 1)
        self.assertEqual(screen.last_request["request_id"], 1)

    def test_temporary_store_bounded_and_closed(self):
        images = TemporaryImages({"image_host":"127.0.0.1","image_port":0})
        try:
            first = images.publish(b"png")
            for _ in range(16):
                images.publish(b"png")
            self.assertEqual(len(images.images),16)
            with self.assertRaises(HTTPError):
                urlopen(first, timeout=2)
        finally:
            images.stop()
        with self.assertRaises(RuntimeError):
            images.publish(b"png")

    def test_temporary_store_uses_the_sdk_wired_endpoint(self):
        images = TemporaryImages({"image_port": 0})
        self.addCleanup(images.stop)
        wired_endpoint = Mock(return_value=("eth0", "192.0.2.2"))
        server = Mock(server_address=("192.0.2.2", 15849), server_port=15849)
        with patch.dict(os.environ, {"Q1_ROBOT_IP": "192.0.2.1"}), patch.dict(
            sys.modules, {"sdk_network": NS(wired_endpoint=wired_endpoint)}
        ), patch("screen_media.ThreadingHTTPServer", return_value=server) as listen:
            url = images.publish(b"png")
        wired_endpoint.assert_called_once_with("192.0.2.1")
        self.assertEqual(listen.call_args.args[0], ("192.0.2.2", 0))
        self.assertTrue(url.startswith("http://192.0.2.2:15849/"))

    def test_unavailable_wired_endpoint_explains_explicit_image_host(self):
        media = ScreenMediaCard(self.screen, {"image_port": 0})
        self.addCleanup(media.stop)
        endpoint = Mock(side_effect=RuntimeError("no direct link"))
        with patch.dict(os.environ, {"Q1_ROBOT_IP": "192.0.2.1", "Q1_FASTDDS_PROFILE": "/fixture.xml"}), patch.dict(
            sys.modules, {"sdk_network": NS(wired_endpoint=endpoint)}
        ):
            reply = media.dispatch("draw", {"drawing": "[]"})
        self.assertEqual(reply["state"], "error")
        self.assertIn("screen_media.image_host", reply["message"])
        self.assertFalse(reply["request_sent"])
        self.screen._request.assert_not_called()

    def test_unverified_loopback_explains_the_image_host_override(self):
        for config, override, label in (
            ({"image_host": "127.0.0.1"}, {}, "image_host"),
            ({}, {"Q1_SCREEN_IMAGE_HOST": "127.0.0.1"}, "Q1_SCREEN_IMAGE_HOST"),
        ):
            with self.subTest(config=config, override=override):
                media = ScreenMediaCard(self.screen, {**config, "image_port": 0})
                self.addCleanup(media.stop)
                endpoint = Mock(side_effect=RuntimeError("no direct link"))
                with patch.dict(os.environ, {"Q1_ROBOT_IP": "192.0.2.1", **override}), patch.dict(
                    sys.modules, {"sdk_network": NS(wired_endpoint=endpoint)}
                ), patch("screen_media.ThreadingHTTPServer") as listen:
                    reply = media.dispatch("draw", {"drawing": "[]"})
                self.assertEqual(reply["state"], "error")
                self.assertIn(label, reply["message"])
                self.assertIn("Q1 可访问", reply["message"])
                self.assertFalse(reply["request_sent"])
                endpoint.assert_called_once_with("192.0.2.1")
                listen.assert_not_called()
        self.screen._request.assert_not_called()

    def test_remote_q1_cannot_be_given_a_loopback_image_url(self):
        for host, endpoint, override in (("127.0.0.1", ("eth0", "192.0.2.2"), {}),
                                         ("127.0.0.2", ("eth0", "192.0.2.2"), {}),
                                         (None, ("eth0", "127.0.0.1"), {}),
                                         (None, ("eth0", "192.0.2.2"), {"Q1_SCREEN_IMAGE_HOST": "127.0.0.1"})):
            with self.subTest(host=host, override=override):
                media = ScreenMediaCard(self.screen, {"image_host": host, "image_port": 0})
                self.addCleanup(media.stop)
                wired_endpoint = Mock(return_value=endpoint)
                with patch.dict(os.environ, {"Q1_ROBOT_IP": "192.0.2.1", **override}), patch.dict(
                    sys.modules, {"sdk_network": NS(wired_endpoint=wired_endpoint)}
                ), patch("screen_media.ThreadingHTTPServer") as listen:
                    reply = media.dispatch("draw", {"drawing": "[]"})
                wired_endpoint.assert_called_once_with("192.0.2.1")
                self.assertEqual(reply["state"], "error")
                self.assertIn("回环地址", reply["message"])
                self.assertFalse(reply["request_sent"])
                listen.assert_not_called()
                self.assertIsNone(media.images.server)
        self.screen._request.assert_not_called()

    def test_local_q1_can_use_a_loopback_image_url(self):
        images = TemporaryImages({"image_host": "127.0.0.1", "image_port": 0})
        self.addCleanup(images.stop)
        wired_endpoint = Mock(return_value=None)
        with patch.dict(os.environ, {"Q1_ROBOT_IP": "192.0.2.1"}), patch.dict(
            sys.modules, {"sdk_network": NS(wired_endpoint=wired_endpoint)}
        ):
            url = images.publish(b"png")
        wired_endpoint.assert_called_once_with("192.0.2.1")
        with urlopen(url, timeout=2) as response:
            self.assertEqual(response.read(), b"png")

    def test_bad_http_config_fails_lazily_without_binding(self):
        for host, port in (("127.0.0.1", -1), ("127.0.0.1", "bad"), ("127.0.0.1", 65536),
                           ("0", 0), ("0.0.0.0", 0), ("localhost", 0)):
            with self.subTest(host=host, port=port):
                media = ScreenMediaCard(self.screen, {"image_host": host, "image_port": port, "font_path": FONT})
                self.addCleanup(media.stop)
                self.assertEqual(media.dispatch("draw", {"drawing": "[]"})["state"], "error")
                self.assertIsNone(media.images.server)
                self.screen._request.assert_not_called()

    def test_deployment_image_host_and_port_override_config_independently(self):
        for config, env in (
            ({"image_host": "bad", "image_port": 0}, {"Q1_SCREEN_IMAGE_HOST": "127.0.0.1", "Q1_SCREEN_IMAGE_PORT": ""}),
            ({"image_host": "127.0.0.1", "image_port": "bad"}, {"Q1_SCREEN_IMAGE_HOST": "", "Q1_SCREEN_IMAGE_PORT": "0"}),
            ({"image_host": "127.0.0.1", "image_port": 0}, {"Q1_SCREEN_IMAGE_HOST": "", "Q1_SCREEN_IMAGE_PORT": ""}),
        ):
            with self.subTest(config=config, env=env):
                images = TemporaryImages(config)
                self.addCleanup(images.stop)
                with patch.dict(os.environ, env):
                    url = images.publish(b"png")
                self.assertTrue(url.startswith("http://127.0.0.1:"))
                with urlopen(url, timeout=2) as response:
                    self.assertEqual(response.read(), b"png")

    def test_invalid_deployment_override_fails_only_when_publishing(self):
        for variable, values in (
            ("Q1_SCREEN_IMAGE_PORT", ("-1", "65536", " 80", "1.5", "1_000", "１２３", "bad")),
            ("Q1_SCREEN_IMAGE_HOST", ("localhost", "0.0.0.0", "127.0.0.1 ")),
        ):
            for value in values:
                with self.subTest(variable=variable, value=value), patch.dict(os.environ, {variable: value}):
                    media = ScreenMediaCard(self.screen, {"image_host": "127.0.0.1", "image_port": 0})
                    self.addCleanup(media.stop)
                    self.assertTrue(media.dispatch("reset", {})["accepted"])
                    self.screen._request.reset_mock()
                    result = media.dispatch("draw", {"drawing": "[]"})
                    self.assertEqual(result["state"], "error")
                    self.assertIn(variable, result["message"])
                    self.assertFalse(result["request_sent"])
                    self.assertIsNone(media.images.server)
                    self.screen._request.assert_not_called()

    def test_empty_config_and_bad_font_do_not_prevent_screen_dispatch(self):
        default_media = ScreenMediaCard(self.screen, None)
        self.addCleanup(default_media.stop)
        self.assertTrue(default_media.dispatch("reset", {})["accepted"])
        bad_font_media = ScreenMediaCard(self.screen, {"font_path": None})
        self.addCleanup(bad_font_media.stop)
        self.assertEqual(bad_font_media.dispatch("show_text", {"text": "Q1"})["state"], "error")
        self.assertTrue(bad_font_media.dispatch("reset", {})["accepted"])

    def test_failed_server_thread_start_does_not_leave_a_dead_server(self):
        images = TemporaryImages({"image_host": "127.0.0.1", "image_port": 0})
        self.addCleanup(images.stop)
        with patch("screen_media.threading.Thread.start", side_effect=RuntimeError("thread unavailable")):
            with self.assertRaises(RuntimeError):
                images.publish(b"png")
        self.assertIsNone(images.server)
        self.assertIsNone(images.thread)
        with urlopen(images.publish(b"png"), timeout=2) as response:
            self.assertEqual(response.read(), b"png")


if __name__ == "__main__":
    unittest.main()
