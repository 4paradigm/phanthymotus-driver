"""Offline screen-media contracts; no robot or vendor ROS installation required."""
import base64
from contextlib import nullcontext
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import os
import subprocess
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import urlopen

from PIL import Image
import yaml

Q1 = Path(__file__).resolve().parents[1]
for path in (Q1, Q1.parents[1]):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from expression import REPLY_TIMEOUT, ExpressionCard
from screen_media import FONT_PATH, ScreenMediaCard, TemporaryImages, render_drawing
from screen_player import (STOP_REPLY_TIMEOUT, ScreenPlayer, effect_requests,
                           interpret_response, playback_spec, screen_worker)

FONT = next((str(p) for p in (Path(FONT_PATH), Path("C:/Windows/Fonts/msyh.ttc")) if p.exists()),
            "DejaVuSans.ttf")
LOCAL = {"image_host": "127.0.0.1", "image_port": 0}


class ScreenMediaTests(unittest.TestCase):
    def setUp(self):
        env = patch.dict(os.environ, Q1_SCREEN_MODE="", Q1_SCREEN_EFFECTS="", Q1_ROBOT_IP="",
                         Q1_SCREEN_IMAGE_HOST="", Q1_SCREEN_IMAGE_PORT="", Q1_SCREEN_IMAGE_ORIGINS="")
        env.start()
        self.addCleanup(env.stop)
        self.media = ScreenMediaCard.from_config(93, dict(LOCAL, font_path=FONT))
        self.addCleanup(self.media.stop)
        self.screen = self.media.screen
        self.expression = ExpressionCard(self.screen)
        self.request = self.screen._request = Mock(return_value={
            "state": "accepted", "accepted": True, "request_sent": True, "playback_completed": None})

    def test_bad_mode_disables_preparation_only(self):
        for env, mode in (("MP4", "mp4"), ("mp4 ", "image"), ("", "video")):
            with self.subTest(env=env), patch.dict(os.environ, Q1_SCREEN_MODE=env):
                card = ScreenMediaCard(self.screen, {"mode": mode})
                self.addCleanup(card.stop)
                with patch.object(self.screen, "start") as start, patch("builtins.print") as log:
                    card.start()
                start.assert_called_once()
                info = card.dispatch("info", {})
                self.assertIsNone(info["mode"])
                error = info["mode_config_error"]
                self.assertIn("Q1_SCREEN_MODE", error)
                self.assertIn(error, str(log.call_args_list))
                self.assertIn(error, card.dispatch("ui", {})["html"])
                self.assertIn(error, card.get_tool()["inputSchema"]["properties"]["path"]["description"])
                self.request.reset_mock()
                for action in ("draw", "show_image"):
                    response = card.dispatch(action, {"drawing": "[]", "path": "/demo.png"})
                    self.assertEqual((response["message"], response["request_sent"]), (error, False))
                self.request.assert_not_called()
                self.assertTrue(card.dispatch("play_video", {"path": "/demo.mp4"})["accepted"])
                self.assertTrue(card.dispatch("reset", {})["accepted"])

    @patch("screen_fetch.subprocess.run")
    def test_invalid_inputs_never_download_or_play(self, download):
        os.environ["Q1_SCREEN_IMAGE_ORIGINS"] = "https://media.example.test"
        cases = {
            "show_image": [{"path": p} for p in ("", "a.png", "/a.mp4", "https://", "file:///a.png",
                "http://user:pass@example.test/a.png", "https://other.example.test/a.png",
                "https://media.example.test:8443/a.png", "http://media.example.test/a.png", "//host/a.png")],
            "play_video": [{"path": "https://example.test/demo.mp4"}] + [
                {"path": "/demo.mp4", "loop_count": n} for n in (-1, True, 2147483648)],
            "show_text": [{"text": "Q1", "font_size": 0}, {"text": "Q1", "_screen_poll": 1}],
            "show_drawing": [{"image_base64": "invalid"}],
            "draw": [{"drawing": s} for s in ('{}', '[{"type":"unknown"}]',
                                             '[{"type":"line","points":[[0,0],[800,0]]}]')],
        }
        for action, requests in cases.items():
            for args in requests:
                with self.subTest(action=action, args=args):
                    r = self.media.dispatch(action, args)
                    self.assertEqual((r["state"], r["accepted"], r["request_sent"]), ("error", False, False))
        download.assert_not_called()
        self.request.assert_not_called()
        self.assertIsNone(self.media.images.server)
        self.assertEqual(self.media.dispatch("info", {})["last_request"]["state"], "error")
        self.media.font_path = None
        self.assertEqual(self.media.dispatch("show_text", {"text": "Q1"})["state"], "error")
        self.assertTrue(self.media.dispatch("reset", {})["accepted"])

    def published(self, action, **args):
        reply = self.media.dispatch(action, args)
        self.assertTrue(reply["accepted"], reply)
        self.assertEqual(reply["requested_action"], action)
        method, params = self.request.call_args.args
        self.assertEqual(method, "show_image")
        url = params["path"]
        with urlopen(url, timeout=2) as response:
            self.assertEqual(response.headers["Content-Type"], "image/png")
            self.assertEqual(response.headers["Cache-Control"], "no-store")
            image = Image.open(BytesIO(response.read()))
        self.assertEqual((image.format, image.size), ("PNG", (800, 480)))
        return url, image

    def test_remote_and_uploaded_images_are_rerendered(self):
        data = BytesIO()
        Image.new("RGBA", (100, 100), (255, 0, 0, 128)).save(data, format="PNG")
        url = self.media.images.publish(data.getvalue())
        os.environ["Q1_SCREEN_IMAGE_ORIGINS"] = url.rsplit("/", 1)[0]
        loaded, image = self.published("show_image", path=url)
        uploaded, drawing = self.published("show_drawing", image_base64=base64.b64encode(data.getvalue()).decode())
        self.assertEqual(len({url, loaded, uploaded}), 3)
        for frame in (image, drawing):
            self.assertEqual(frame.getpixel((400, 240)), (128, 0, 0))
            self.assertEqual(frame.getpixel((0, 0)), (0, 0, 0))

    def test_shapes_and_text_survive_a_screen_switch(self):
        items = [
            {"type":"line","points":[[10,10],[100,10]],"color":"red"},
            {"type":"polyline","points":[[50,80],[100,80],[100,100]],"color":"white"},
            {"type":"rectangle","start":[150,10],"end":[250,100],"fill":"#00ff00"},
            {"type":"circle","center":[350,60],"radius":40,"fill":"blue"},
            {"type":"arrow","points":[[400,80],[550,80]],"color":"yellow"},
            {"type":"text","position":[10,200],"text":"启元 Q1","font_size":48},
        ]
        url, image = self.published("draw", drawing=json.dumps(items))
        for p, expected in (((50,10),(255,0,0)), ((100,90),(255,255,255)),
                            ((200,50),(0,255,0)), ((350,60),(0,0,255)),
                            ((500,80),(255,255,0))):
            self.assertEqual(image.getpixel(p), expected)
        self.assertIsNotNone(image.crop((0,200,350,300)).getbbox())
        second, text = self.published("show_text", text="欢迎参观\nWelcome", font_size=60)
        self.assertIsNotNone(text.getbbox())
        self.assertNotEqual(url, second)
        with urlopen(url, timeout=2) as response:
            self.assertEqual(Image.open(BytesIO(response.read())).tobytes(), image.tobytes())
        self.assertTrue(self.expression.dispatch("play", {"emotion": "happy"})["accepted"])
        info = self.media.dispatch("info", {})
        self.assertEqual((info["mode"], info["mode_config_error"], info["last_request"]["action"]),
                         ("image", None, "show_text"))

    def test_blank_canvas_tap_and_round_line_caps(self):
        def bounds(*items):
            return Image.open(BytesIO(render_drawing({"drawing": json.dumps(items)}, FONT))).getbbox()

        self.assertIsNone(bounds())
        tap = dict(type="polyline", points=[[100, 100], [100, 100]], width=40)
        self.assertEqual(bounds(tap), (80, 80, 120, 120))
        box = bounds(dict(type="line", points=[[100, 100], [200, 100]], width=20))
        self.assertEqual(box[::2], (90, 210))
        self.assertIn(box[1], (90, 91))
        self.assertIn(box[3], (110, 111))

    def _serve(self, handler):
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        threading.Thread(target=server.serve_forever, args=(.05,), daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return f"http://127.0.0.1:{server.server_port}"

    def test_native_workbench(self):
        with patch.object(self.screen, "start"), patch("builtins.print") as log:
            self.media.start()
        self.assertRegex(str(log.call_args_list), "mode=image.*Q1_SCREEN_MODE=mp4")
        schema = self.media.get_tool()["inputSchema"]
        poll = schema["properties"]["_screen_poll"]
        self.assertEqual(poll["type"], "boolean")
        self.assertIs(poll["default"], False)
        for spec in schema["x-action-params"].values():
            self.assertNotIn("_screen_poll", spec["params"])
        spec = schema["x-workbench"]
        page = self.media.dispatch(spec["entry"], {})
        self.assertEqual(page["protocol"], spec["protocol"])
        self.assertEqual(set(spec["actions"]), {"info", "stop", "draw", "show_drawing", "reset"})
        self.assertTrue({"start", "stop"}.isdisjoint(schema["x-action-params"]))
        self.assertEqual(set(schema["x-action-params"]["info"]["params"]), {"action_id", "submission_id"})
        self.assertNotIn("duration_sec", schema["properties"])
        self.assertIn("原生图片模式支持任意目录", schema["properties"]["path"]["description"])
        self.assertIn("'image' === 'mp4'", page["html"])
        self.assertEqual(self.media.dispatch("stop", {})["state"], "idle")
        self.request.assert_not_called()
        cards = yaml.safe_load((Q1 / "driver.yaml").read_text(encoding="utf-8"))["cards"]
        self.assertIn({"name": "screen_media", "type": "actuator"}, cards)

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
        from common.vendor_runtime import DriverBundle, make_handler
        bundle = DriverBundle([self.expression, self.media])
        url = self._serve(make_handler(lambda: bundle, "fixture", "fixture"))

        def call(action, **args):
            params = {"name": "screen_media", "arguments": dict(args, action=action)}
            data = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": params}).encode()
            with urlopen(url + "/mcp", data=data, timeout=2) as response:
                return json.loads(json.load(response)["result"]["content"][0]["text"])

        reply = dict(self.request.return_value, request_id=18)
        self.request.side_effect = lambda *_: reply if release.wait(5) else {}
        try:
            with patch("screen_media.SYNC_WAIT", .05):
                pending = call("show_image", path="/opt/demo.png")
            token = pending["action_id"]
            self.assertEqual(pending["state"], "pending")
            self.assertIsNone(pending["accepted"])
            self.assertEqual(call("info", action_id=token), pending)
            for action in ("reset", "draw", "info"):
                busy = call(action, drawing="[]")
                self.assertEqual((busy["state"], busy["busy"], busy["request_sent"]), ("busy", True, False))
            self.assertEqual(self.expression.dispatch("play", {"emotion": "happy"})["state"], "busy")
            self.assertFalse(posts)
        finally:
            release.set()
        self.assertTrue(posted.wait(4))
        self.screen.last_request = {"action": "on_idle"}
        self.assertEqual(call("info", action_id=token),
                         dict(reply, action_id=token, requested_action="show_image"))
        (path, event), = posts
        self.assertEqual(path, "/api/acp/complete")
        self.assertEqual((event["tool"], event["action_id"], event["status"]),
                         ("screen_media", token, "completed"))
        self.assertEqual(event["result"], dict(reply, requested_action="show_image"))
        self.request.assert_called_once()

    def test_image_server_start_failure_eviction_and_shutdown(self):
        images = self.media.images
        with patch("screen_media.threading.Thread.start", side_effect=RuntimeError), self.assertRaises(RuntimeError):
            images.publish(b"png")
        self.assertIsNone(images.server)
        first = images.publish(b"png")
        for _ in range(16):
            latest = images.publish(b"png")
        with urlopen(latest, timeout=2) as response:
            self.assertEqual(response.read(), b"png")
        self.assertEqual(len(images.images), 16)
        for url in (first, first.rsplit("/", 1)[0] + "/private.txt"):
            with self.assertRaises(HTTPError) as error:
                urlopen(url, timeout=2)
            self.assertEqual(error.exception.code, 404)
            error.exception.close()
        images.stop()
        self.assertRaises(RuntimeError, images.publish, b"png")

    def test_sdk_endpoint_and_local_overrides(self):
        os.environ["Q1_ROBOT_IP"] = "192.0.2.1"
        wired = Mock(return_value=("eth0", "192.0.2.2"))
        with patch.dict(sys.modules, sdk_network=NS(wired_endpoint=wired)):
            images = TemporaryImages({"image_port": 0})
            self.addCleanup(images.stop)
            with patch("screen_media.ThreadingHTTPServer") as listen:
                listen.return_value.server_address = ("192.0.2.2", 15849)
                listen.return_value.server_port = 15849
                self.assertTrue(images.publish(b"png").startswith("http://192.0.2.2:15849/"))
                self.assertEqual(listen.call_args.args[0], ("192.0.2.2", 0))
                wired.assert_called_once_with("192.0.2.1")
            wired.return_value = None  # Driver and player on the same host.
            for config, host, port in ((dict(LOCAL, image_host="bad"), "127.0.0.1", ""),
                                       (dict(LOCAL, image_port="bad"), "", "0"), (LOCAL, "", "")):
                images = TemporaryImages(config)
                self.addCleanup(images.stop)
                with patch.dict(os.environ, Q1_SCREEN_IMAGE_HOST=host, Q1_SCREEN_IMAGE_PORT=port):
                    with urlopen(images.publish(b"png"), timeout=2) as response:
                        self.assertEqual(response.read(), b"png")

    def check_unreachable(self, config, reason, **env):
        with self.subTest(config=config, env=env), patch.dict(os.environ, env), \
                patch("screen_media.ThreadingHTTPServer") as listen:
            card = ScreenMediaCard(self.screen, config)
            self.addCleanup(card.stop)
            self.assertTrue(card.dispatch("reset", {})["accepted"])
            self.request.reset_mock()
            reply = card.dispatch("draw", {"drawing": "[]"})
            self.assertEqual((reply["state"], reply["request_sent"]), ("error", False))
            self.assertIn(reason, reply["message"])
            listen.assert_not_called()
            self.request.assert_not_called()

    def test_external_robot_requires_reachable_endpoint(self):
        os.environ["Q1_ROBOT_IP"] = "192.0.2.1"
        wired = Mock()
        with patch.dict(sys.modules, sdk_network=NS(wired_endpoint=wired)):
            for reason, endpoint in (("Q1 可访问", RuntimeError()), ("回环地址", ("eth0", "127.0.0.1"))):
                wired.side_effect = [endpoint] * 3
                self.check_unreachable({}, reason)
                self.check_unreachable(LOCAL, reason)
                self.check_unreachable({}, reason, Q1_SCREEN_IMAGE_HOST="127.0.0.2")

    def test_invalid_host_and_port_at_publish_time(self):
        for key, values in (("image_port", (-1, 65536, " 80", "1.5", "1_000", "１２３", "bad")),
                            ("image_host", ("0", "0.0.0.0", "localhost", "127.0.0.1 "))):
            name = "Q1_SCREEN_" + key.upper()
            for value in values:
                self.check_unreachable({**LOCAL, key: value}, key)
                self.check_unreachable(LOCAL, name, **{name: str(value)})


@patch.dict(os.environ, Q1_SCREEN_MODE="", Q1_SCREEN_EFFECTS="")
class ScreenPlayerContracts(unittest.TestCase):
    def test_bundles_start_and_release_one_worker_in_either_card_order(self):
        from common.vendor_runtime import DriverBundle
        for order in ("expression_only", "expression_first", "media_first"):
            with self.subTest(order=order):
                media = ScreenMediaCard.from_config(93, {"effects": {"on_thinking": {"emotion": "thinking"}}})
                self.addCleanup(media.stop)
                player = media.screen
                expression = ExpressionCard(player)
                cards = [expression] if order == "expression_only" else [expression, media]
                bundle = DriverBundle(cards[::-1] if order == "media_first" else cards)
                self.assertIsNone(player.events)
                player._request = Mock(return_value={"state": "accepted", "accepted": True})
                with patch.object(player, "worker", pid=None) as worker:
                    worker.start.side_effect = lambda: setattr(worker, "pid", 17)
                    worker.is_alive.return_value = False
                    bundle.start_all()
                    expression.dispatch("stop", {})
                    worker.join.assert_not_called()
                    if media in cards:
                        media.dispatch("start", {})
                        for hook in ("on_speaking", "on_thinking"):
                            media.dispatch("effect", {"hook_id": hook})
                    bundle.stop_all()
                    bundle.stop_all()
                    worker.start.assert_called_once_with()
                    worker.join.assert_called_once_with(timeout=3)
                    worker.terminate.assert_not_called()
                self.assertTrue(player.closed.is_set() and player.channel.closed and player.child.closed)
                if media in cards:
                    self.assertEqual([c.args[0] for c in player._request.call_args_list], ["play_effect", "reset"])
                    player._request.assert_called_with("reset", {}, reply_timeout=STOP_REPLY_TIMEOUT)
                else:
                    player._request.assert_not_called()

    def test_invalid_effect_settings(self):
        for bad in ({"on_unknown": {}}, {"on_idle": {}}, {"on_error": "bad"},
                    {"on_error": {"emotion": "confused", "repeat": 1}},
                    {"on_error": {"e_path": "/opt/error.mp4", "repeat": 1}},
                    {"on_error": {"emotion": "confused", "repeat": False}},
                    {"on_kws_wakeup": {"emotion": "cool", "duration_s": 3600, "repeat": 2147483647}}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                effect_requests({"effects": bad})
        for value in (0, -1, True, "3", float("nan"), float("inf"), 3601):
            with self.subTest(seconds=value), self.assertRaises(ValueError):
                effect_requests({"effects": {"on_hearing": {"emotion": "cool", "duration_s": value}}})
        os.environ["Q1_SCREEN_EFFECTS"] = "unknown"
        self.assertRaises(ValueError, effect_requests, {})

    def test_import_from_repo_and_driver_without_path_overrides(self):
        for cwd, prefix in ((Q1.parents[1], "from primebot.q1 "), (Q1, "")):
            code = f"""import sys
paths = sys.path.copy()
{prefix}import expression, screen_player, speech_face
assert screen_player.SpeakingArbiter is speech_face.SpeakingArbiter
assert screen_player.expression is expression
assert sys.path == paths"""
            subprocess.run([sys.executable.strip(), "-ESB", "-c", code], cwd=cwd, check=True, timeout=10)

    def test_transport_fields_correlation_and_shutdown_budget(self):
        player = ScreenPlayer(93)
        self.addCleanup(player.stop)
        with patch.object(player.worker, "is_alive", return_value=True), patch.object(player, "channel") as wire:
            args = {"path": "/test.PNG", "image_base64": "x" * 100000}
            wire.recv.side_effect = [{"id": 0, "state": "rejected"}, {"id": 1, "state": "accepted"}]
            self.assertEqual(player.submit("show_image", args, "screen_media")["state"], "accepted")
            wire.send.assert_called_once_with({"id": 1, "action": "show_image",
                                               "spec": playback_spec("show_image", args)})
        for budget, expected in ((None, .3 + REPLY_TIMEOUT), (STOP_REPLY_TIMEOUT, STOP_REPLY_TIMEOUT)):
            now = 0

            def advance(seconds):
                nonlocal now
                now += seconds
                return False

            with player.lock, patch.object(player.worker, "is_alive", return_value=True), \
                    patch.object(player, "channel") as channel, patch("screen_player.time.monotonic", lambda: now):
                channel.send.side_effect = lambda _: advance(.3)
                channel.poll.side_effect = advance
                self.assertEqual(player._request("reset", {}, reply_timeout=budget)["state"], "unknown")
                self.assertAlmostEqual(now, expected)
                channel.send.assert_called_once()
                channel.recv.assert_not_called()

    def test_shutdown_release_exception_logs_its_type_and_still_closes(self):
        player = ScreenPlayer(93)
        player.speech_effect = Mock()
        player.speech_effect.stop_canvas.side_effect = RuntimeError("sensitive error message")
        with patch("builtins.print") as log:
            player.stop()
        log.assert_called_once_with("[screen_media] speech release during shutdown failed: RuntimeError", flush=True)
        self.assertTrue(player.closed.is_set())

    def test_video_loops_and_admission(self):
        for n in (0, 1, 3, 2147483647):
            spec = playback_spec("play_video", {"path": "/demo.mp4", "loop_count": n})
            self.assertEqual(spec["loop_count"], n)
            for code, status in ((0, 1), (1, 1), (0, 2)):
                result = interpret_response(code, status, "", spec)
                self.assertEqual(result["accepted"], (code, status) == (0, 1))
                self.assertIsNone(result["playback_completed"])
                self.assertNotIn("Q1_SCREEN_MODE", result["message"])

    def worker(self, action, *, code=0, status=1, reason=0, message="", done=True):
        node, pipe, stopping = Mock(), Mock(), Mock()
        request = NS(header=NS(header=NS()))
        args = {"path": "https://host.test/file.png?rev=2"}
        spec = None if action == "info" else playback_spec(action, args)
        pipe.recv.return_value = {"id": 123, "action": action, "spec": spec}
        stopping.is_set.side_effect = [False, True]
        client = node.create_client.return_value
        future = client.call_async.return_value
        future.done.return_value = done
        header = NS(header=NS(code=code), status=NS(value=status, reason=reason), message=message)
        future.result.return_value = NS(header=header)
        with patch.dict(sys.modules, {
            "rclpy": Mock(), "sdk_network": NS(vendor_node=lambda *a: nullcontext(node)),
            "aimdk_msgs.srv": NS(PlayEmotion=NS(Request=lambda: request)),
        }):
            screen_worker(93, pipe, stopping, None if action == "show_image" else Mock())
        result = pipe.send.call_args.args[0]
        self.assertEqual(result["id"], 123)
        if action == "info":
            client.call_async.assert_not_called()
        else:
            client.call_async.assert_called_once_with(request)
            self.assertIsNone(result["playback_completed"])
        return request, result, client

    def test_native_image_rejection(self):
        request, r, _ = self.worker("show_image", code=5, status=2, reason=38, message="文件无法读取")
        self.assertEqual((request.type, r["state"], r["accepted"]), ("image", "rejected", False))
        self.assertEqual(request.file_paths, ["https://host.test/file.png?rev=2"])
        self.assertEqual((r["response_code"], r["response_status"], r["response_reason"]), (5, 2, 38))
        for text in ("文件无法读取", "Q1_SCREEN_MODE=mp4", "SFTP"):
            self.assertIn(text, r["message"])

    def test_worker_timeout_cancels_without_retry(self):
        with patch("screen_player.CALL_TIMEOUT", 0):
            _, result, client = self.worker("show_image", done=False)
        self.assertEqual((result["state"], result["request_sent"], result["accepted"]), ("unknown", True, None))
        future = client.call_async.return_value
        future.cancel.assert_called_once()
        client.remove_pending_request.assert_called_once_with(future)

    def test_broken_speech_observer_does_not_disable_expression(self):
        with patch("screen_speech.NativeSpeech", side_effect=RuntimeError("sensitive")), patch("builtins.print") as log:
            request, result, _ = self.worker("reset")
            _, info, _ = self.worker("info")
        self.assertEqual(request.emotion_ids, [3001])
        self.assertTrue(result["accepted"])
        self.assertTrue(info["service_ready"])
        self.assertEqual(info["native_speech_error"], "RuntimeError")
        self.assertNotIn("sensitive", str(log.call_args_list))
