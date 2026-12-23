"""Q1 legacy screen path. Only the local fixture is allowed to serve files."""
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
for path in (Q1, Q1.parents[1]):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from screen_player import ScreenPlayer, playback_spec
import screen_media as media
import screen_transfer as transfer

FONT = next((str(p) for p in (Path(media.FONT_PATH), Path("C:/Windows/Fonts/msyh.ttc"))
             if p.exists()), "DejaVuSans.ttf")
DRAW = {"drawing": json.dumps([
    {"type": "polyline", "points": [[10, 10], [40, 20], [70, 10]]},
    {"type": "rectangle", "start": [80, 20], "end": [300, 300]},
    {"type": "circle", "center": [200, 150], "radius": 60},
    {"type": "arrow", "points": [[350, 240], [750, 240]], "width": 12},
]), "animate": True, "duration_sec": 1}
SERVER = os.getenv("Q1_TEST_SFTP_SERVER")


class ScreenMp4Tests(unittest.TestCase):
    def setUp(self):
        env = patch.dict(os.environ, Q1_SCREEN_MODE="mp4", Q1_SCREEN_IMAGE_ORIGINS="",
                         Q1_ROBOT_IP="192.0.2.1", Q1_SCREEN_SFTP_USER="screen",
                         Q1_SCREEN_EFFECTS="")
        env.start()
        self.addCleanup(env.stop)
        screen = self.screen = ScreenPlayer(93)
        screen._request = Mock(return_value={"accepted": True, "state": "accepted",
                                             "request_sent": True, "playback_completed": None})
        self.card = media.ScreenMediaCard(screen, {"mode": "image", "font_path": FONT})
        self.addCleanup(self.card.stop)

    def test_schema_workbench_and_direct_actions(self):
        schema = self.card.get_tool()["inputSchema"]
        actions = schema["x-action-params"]
        self.assertEqual(set(schema["x-completion"]["actions"]), {"draw", "show_image", "show_drawing", "show_text"})
        self.assertGreaterEqual(schema["x-completion"]["timeout"], 18)
        for name in ("draw", "show_image", "show_drawing", "show_text"):
            self.assertIn("duration_sec", actions[name]["params"])
        self.assertIn("animate", actions["draw"]["params"])
        self.assertIn("show_drawing", schema["x-workbench"]["actions"])
        self.assertIn("'mp4' === 'mp4'", self.card.dispatch("ui", {})["html"])
        with patch.object(self.card.transfer, "_batch") as batch:
            args = {"path": "/opt/demo.mp4", "loop_count": 3}
            self.card.dispatch("play_video", args)
            self.screen._request.assert_called_once_with("play_video", args)
            self.card.dispatch("reset", {})
            self.screen._request.assert_called_with("reset", {})
            batch.assert_not_called()
        os.environ["Q1_SCREEN_MODE"] = ""
        native = media.ScreenMediaCard(self.screen, {})
        self.assertIsNone(native.transfer)
        self.assertNotIn("duration_sec", native.get_tool()["inputSchema"]["properties"])
        self.assertIn("'image' === 'mp4'", native.dispatch("ui", {})["html"])

    def test_start_and_info_check_local_settings_without_blocking_other_actions(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(transfer, "AUTH", Path(directory)), \
                patch.object(self.screen, "start") as start, patch.object(subprocess, "run") as sftp, \
                patch("builtins.print") as log:
            self.card.start()
            start.assert_called_once_with()
            self.screen._request.assert_not_called()
            self.assertIn("Q1_SCREEN_AUTH_DIR", str(log.call_args_list))
            self.assertIn("Q1_SCREEN_AUTH_DIR", self.card.dispatch("info", {})["sftp_config_error"])
            self.assertTrue(self.card.dispatch("play_video", {"path": "/opt/demo.mp4"})["accepted"])
            self.assertTrue(self.card.dispatch("reset", {})["accepted"])

            for name in ("id_ed25519", "known_hosts"):
                (transfer.AUTH / name).touch()
            self.assertIsNone(self.card.dispatch("info", {})["sftp_config_error"])
            with patch.dict(os.environ, Q1_SCREEN_SFTP_USER="invalid user"):
                self.assertIn("SFTP", self.card.dispatch("info", {})["sftp_config_error"])
            sftp.assert_not_called()

    def test_all_inputs_share_one_playback_path_and_never_open_http(self):
        picture = media.render_drawing(DRAW, FONT)
        with patch.object(media, "encode_mp4", return_value=b"clip") as encode, \
                patch.object(self.card.transfer, "publish", return_value="/tmp/a.mp4") as publish, \
                patch.object(self.card.transfer, "read_picture", return_value=picture) as read:
            for action, args in (("show_text", {"text": "你好，启元！"}),
                                 ("draw", DRAW),
                                 ("show_image", {"path": transfer.PLAYER_DIR + "/input.png"}),
                                 ("show_drawing", {"image_base64": base64.b64encode(picture).decode()})):
                result = self.card.dispatch(action, dict(args, loop_count=0))
                self.assertTrue(result["accepted"], result)
                self.assertEqual(self.screen.last_request["action"], action)
                self.assertEqual(self.screen._request.call_args.args,
                                 ("play_video", {"path": "/tmp/a.mp4", "loop_count": 1}))
                self.assertEqual(publish.call_args.args[1], encode.call_args.kwargs["deadline"])
                self.assertEqual(encode.call_args.args[1], 1 if action == "draw" else 5)
                if action == "draw":
                    frames = list(encode.call_args.kwargs["frames"])
                    self.assertEqual(len(frames), 25)
                    self.assertNotEqual(frames[0], frames[10])
                    self.assertEqual(frames[-1], picture)
                else:
                    self.assertTrue(encode.call_args.args[0].startswith(b"\x89PNG"))
            self.assertEqual(publish.call_count, 4)
            read.assert_called_once()
        self.assertIsNone(self.card.images.server)

    def test_request_state_and_no_retry(self):
        with patch.object(media, "encode_mp4", return_value=b"clip") as encode, \
                patch.object(self.card.transfer, "publish", return_value="/tmp/a.mp4") as publish:
            with self.screen.lock:
                self.assertEqual(self.card.dispatch("draw", DRAW)["state"], "busy")
            for args in (dict(DRAW, duration_sec=0), dict(DRAW, duration_sec=True), dict(DRAW, animate="yes")):
                self.assertFalse(self.card.dispatch("draw", args)["request_sent"])
            encode.assert_not_called()
            self.screen._request.return_value = {"state": "unknown", "accepted": None, "request_sent": None}
            result = self.card.dispatch("draw", DRAW)
            self.assertEqual(result["state"], "unknown")
            self.screen._request.assert_called_once()
            publish.assert_called_once()
            publish.side_effect = RuntimeError("SFTP unavailable")
            result = self.card.dispatch("show_text", {"text": "Q1"})
            self.assertFalse(result["request_sent"])
            self.screen._request.assert_called_once()
            last = self.card.dispatch("info", {})["last_request"]
            self.assertEqual((last["action"], last["state"]), ("show_text", "error"))

    def test_missing_sftp_credentials_block_upload_without_falling_back_to_image(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(transfer, "AUTH", Path(directory)), \
                patch.object(media, "encode_mp4", return_value=b"clip"), \
                patch.object(subprocess, "run") as start:
            for present in (None, "id_ed25519", "known_hosts"):
                with self.subTest(present=present):
                    if present:
                        (transfer.AUTH / present).touch()
                    result = self.card.dispatch("draw", {"drawing": "[]"})
                    self.assertFalse(result["request_sent"])
                    self.assertIn("Q1_SCREEN_AUTH_DIR", result["message"])
                    if present:
                        (transfer.AUTH / present).unlink()
            self.assertIsNone(self.card.images.server)
            self.screen._request.assert_not_called()
            start.assert_not_called()

    def test_failed_submission_waits_for_mcp_reply_and_never_replays(self):
        from common.vendor_runtime import DriverBundle, marked_strings
        bundle = DriverBundle([self.card])
        for outcome in ("error", "rejected", "unknown"):
            release = threading.Event()

            def prepare(*_):
                release.wait(4)
                if outcome == "error":
                    raise RuntimeError("上传失败")
                return {"path": "/home/user/motus_screen/demo.mp4", "loop_count": 1}

            self.screen._request.reset_mock()
            self.screen._request.return_value = {"state": outcome, "request_sent": True,
                                                 "accepted": False if outcome == "rejected" else None,
                                                 "playback_completed": None}
            with self.subTest(outcome=outcome), patch.object(media, "SYNC_WAIT", .03), \
                    patch.object(self.card, "_prepare", side_effect=prepare), \
                    patch("common.snapshot_archive.acp_notify") as notify:
                try:
                    pending = bundle.dispatch("screen_media", {"action": "show_text", "text": "Q1"})
                    spec = self.card.get_tool()["inputSchema"]["x-completion"]
                    self.assertEqual(pending["expected_duration_s"] + spec["grace"], 30)
                    token, = marked_strings(pending)
                finally:
                    release.set()
                result = token.future.result(timeout=2)
                self.assertEqual((result["state"], result["requested_action"]), (outcome, "show_text"))
                self.assertIsNone(result["playback_completed"])
                notify.assert_not_called()
                bundle.action_response_sent(token)
                bundle.action_response_sent(token)
                notify.assert_called_once_with(str(token), "error", result, "screen_media", verify_ack=True)
                self.assertEqual(self.screen._request.call_count, 0 if outcome == "error" else 1)

    def test_workbench_polls_bounded_history_without_posting_acp(self):
        from common.vendor_runtime import DriverBundle, marked_strings
        bundle = DriverBundle([self.card])
        tokens = []
        with patch.object(media, "HISTORY_SIZE", 1), patch.object(media, "SYNC_WAIT", .03):
            for client, action, args in (
                    (bundle, "screen_media", {"action": "draw", "_screen_poll": True}),
                    (self.card, "draw", {})):
                release = threading.Event()
                with patch.object(self.card, "_prepare", side_effect=lambda *_: (
                        release.wait(4) and {"path": "/opt/fixture.mp4"})):
                    try:
                        pending = client.dispatch(action, {**args, "drawing": "[]"})
                        tokens.append(pending["action_id"])
                        self.assertFalse(marked_strings(pending))
                        self.assertEqual(self.card.dispatch("info", pending)["state"], "pending")
                    finally:
                        release.set()
                    deadline = time.monotonic() + 2
                    while time.monotonic() < deadline:
                        result = self.card.dispatch("info", pending)
                        if result["state"] != "pending":
                            break
                        time.sleep(.01)
                    self.assertTrue(result["accepted"])
                    self.assertFalse(marked_strings(result))
        with self.card._state:
            self.assertTrue(self.card._state.wait_for(lambda: not self.card._inflight, timeout=1))
        self.assertNotEqual(*tokens)
        for token in (tokens[0], "missing", []):
            self.assertEqual(self.card.dispatch("info", {"action_id": token})["state"], "error")
        self.assertEqual(self.screen._request.call_count, 2)

    def test_shutdown_bounds_blocked_preparation_and_refuses_late_uploads(self):
        from common.vendor_runtime import DriverBundle
        bundle = DriverBundle([self.card])
        blocked, release, notified = threading.Event(), threading.Event(), threading.Event()
        workers = []

        def encode(*args, **kwargs):
            workers.append(threading.current_thread())
            blocked.set()
            release.wait(4)
            return b"clip"

        with patch.object(media, "SYNC_WAIT", .03), patch.object(media, "SHUTDOWN_GRACE", .05), \
                patch.object(media, "encode_mp4", side_effect=encode), \
                patch.object(self.card.transfer, "publish", return_value="/opt/test.mp4") as upload, \
                patch("common.snapshot_archive.acp_notify", side_effect=lambda *a, **kw: notified.set()) as notify:
            try:
                pending = bundle.dispatch("screen_media", {"action": "draw", "drawing": "[]"})
                self.assertTrue(blocked.wait(1))
                bundle.action_response_sent(pending["action_id"])
                shutdown = threading.Thread(target=self.card.stop, daemon=True)
                shutdown.start()
                shutdown.join(1)
                self.assertFalse(shutdown.is_alive(), "shutdown waited for a stalled encoder")
                self.assertTrue(workers[0].daemon)
                with patch("screen_media.threading.Thread.start") as start:
                    self.assertFalse(self.card.dispatch("draw", DRAW)["request_sent"])
                    start.assert_not_called()
            finally:
                release.set()
                for worker in workers:
                    worker.join(2)
            self.assertTrue(notified.is_set())
            notify.assert_called_once()
            result = self.card.dispatch("info", {"action_id": pending["action_id"]})
            self.assertEqual(result["state"], "error")
            self.assertIs(result["request_sent"], False)
            upload.assert_not_called()
            self.screen._request.assert_not_called()

    def test_shutdown_waits_for_accepted_submission_notification_outside_lock(self):
        from common.vendor_runtime import DriverBundle
        bundle = DriverBundle([self.card])
        release, posting, delivered = threading.Event(), threading.Event(), threading.Event()

        def notify(*args, **kwargs):
            posting.set()
            delivered.wait(4)

        def prepare(*_):
            release.wait(4)
            return {"path": "/opt/test.mp4"}

        with patch.object(media, "SYNC_WAIT", .03), patch.object(self.card, "_prepare", side_effect=prepare), \
                patch("common.snapshot_archive.acp_notify", side_effect=notify) as post:
            try:
                pending = bundle.dispatch("screen_media", {"action": "draw", "drawing": "[]"})
                bundle.action_response_sent(pending["action_id"])
                release.set()
                self.assertTrue(posting.wait(1))
                shutdown = threading.Thread(target=self.card.stop, daemon=True)
                shutdown.start()
                self.assertTrue(self.screen.closed.wait(1))
                shutdown.join(.05)
                self.assertTrue(shutdown.is_alive(), "shutdown abandoned the ACP notification")
            finally:
                release.set()
                delivered.set()
            shutdown.join(1)
            self.assertFalse(shutdown.is_alive())
            self.assertEqual(post.call_args.args[1], "completed")
            post.assert_called_once()
            self.screen._request.assert_called_once()

    def test_image_origin_and_size_limits(self):
        picture = media.render_drawing(DRAW, FONT)
        seen = []

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                seen.append(self.path)
                if self.path == "/redirect":
                    self.send_response(302)
                    self.send_header("Location", "/ok")
                else:
                    self.send_response(200)
                self.end_headers()
                self.wfile.write(picture)

            def log_message(self, *_):
                pass

        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        origin = f"http://127.0.0.1:{server.server_port}"

        def show(path):
            return self.card.dispatch("show_image", {"path": origin + path})

        with patch.object(media, "encode_mp4", return_value=b"clip"), \
                patch.object(self.card.transfer, "publish", return_value="/tmp/a.mp4"):
            self.assertFalse(show("/no")["request_sent"])
            os.environ["Q1_SCREEN_IMAGE_ORIGINS"] = origin
            self.assertFalse(show("/redirect")["request_sent"])
            with patch.object(media, "MAX_IMAGE_BYTES", 50):
                self.assertFalse(show("/large")["request_sent"])
            self.assertTrue(show("/ok?rev=1")["accepted"])
        self.assertEqual(seen, ["/redirect", "/large", "/ok?rev=1"])
        self.screen._request.assert_called_once()

    def test_slow_headers_cannot_exhaust_the_workbench_budget(self):
        with patch.dict(os.environ, Q1_SCREEN_IMAGE_ORIGINS="https://example.test"), \
                patch.object(subprocess, "run", side_effect=subprocess.TimeoutExpired("fetch", 4)) as run:
            with self.assertRaisesRegex(RuntimeError, "超时"):
                media.fetch_picture("https://example.test/a.png?private", 100, time.monotonic() + 1)
            self.assertLessEqual(run.call_args.kwargs["timeout"], 1)
            self.assertNotIn("private", str(run.call_args.args))

    @unittest.skipUnless(SERVER and all(shutil.which(cmd) for cmd in ("sftp", "prlimit", "ffmpeg", "ffprobe")),
                         "set Q1_TEST_SFTP_SERVER and install FFmpeg and OpenSSH for the local pipeline")
    def test_real_animation_via_local_sftp_to_playemotion_spec(self):
        real_run = subprocess.run

        def local_run(cmd, **kwargs):
            if "sftp" in cmd:
                cmd = cmd[:cmd.index("sftp")] + ["sftp", "-D", SERVER, "-q", "-b", "-"]
            else:
                self.assertEqual(cmd[0], "ffmpeg")
            return real_run(cmd, **kwargs)

        with tempfile.TemporaryDirectory(dir="/tmp") as directory:
            remote = Path(directory)
            os.environ["Q1_SCREEN_SFTP_DIR"] = directory
            auth = remote / "fixture"
            auth.mkdir()
            for name in ("id_ed25519", "known_hosts"):
                (auth / name).touch()
            with patch.object(transfer, "AUTH", auth), patch.object(subprocess, "run", local_run):
                reply = self.card.dispatch("draw", DRAW)
                deadline = time.monotonic() + 12
                while reply["state"] == "pending" and time.monotonic() < deadline:
                    time.sleep(.05)
                    reply = self.card.dispatch("info", {"action_id": reply["action_id"]})
                self.card.stop()
            self.assertTrue(reply["accepted"], reply)
            self.screen._request.assert_called_once()
            spec = playback_spec(*self.screen._request.call_args.args)
            self.assertEqual((spec["type"], spec["emotion_ids"], spec["loop_count"]), ("file", [], 1))
            path, = spec["file_paths"]
            self.assertTrue(path.startswith(transfer.PLAYER_DIR + "/"))
            clip = remote / Path(path).name
            self.assertEqual(set(remote.iterdir()), {auth, clip})
            probe = real_run(["ffprobe", "-v", "error", "-show_streams", "-of", "json", str(clip)],
                             capture_output=True, check=True, timeout=5)
            stream, = json.loads(probe.stdout)["streams"]
            self.assertEqual((stream["codec_name"], stream["width"], stream["height"], stream["nb_frames"]),
                             ("h264", 800, 480, "25"))


if __name__ == "__main__":
    unittest.main()
