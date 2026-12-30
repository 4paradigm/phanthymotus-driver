"""Q1 MP4 path. Real HTTP and OpenSSH fixtures use only loopback or local pipes."""
import base64
from concurrent.futures import Future, ThreadPoolExecutor, TimeoutError
from contextlib import ExitStack, contextmanager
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

from common.vendor_runtime import DriverBundle, marked_strings
from screen_player import ScreenPlayer, playback_spec
import screen_media as media
import screen_transfer as transfer
import screen_video as video

SERVER = os.getenv("Q1_TEST_SFTP_SERVER")
FFMPEG = shutil.which("ffmpeg") and shutil.which("ffprobe")
CLIP = b"\0\0\0 ftypisom"
FONT = next((str(p) for p in (Path(media.FONT_PATH), Path("C:/Windows/Fonts/msyh.ttc"))
             if p.exists()), "DejaVuSans.ttf")
DRAW = {"drawing": json.dumps([
    {"type": "polyline", "points": [[10, 10], [40, 20], [70, 10]]},
    {"type": "rectangle", "start": [80, 20], "end": [300, 300]},
    {"type": "circle", "center": [200, 150], "radius": 60},
    {"type": "arrow", "points": [[350, 240], [750, 240]], "width": 12},
]), "animate": True, "duration_sec": 1}


def probe(data):
    details = subprocess.check_output(
        ["ffprobe", "-v", "error", "-count_frames", "-show_streams", "-of", "json", "pipe:0"],
        input=data, timeout=10)
    stream, = json.loads(details)["streams"]
    return stream


class VideoTests(unittest.TestCase):
    red, blue = (media.render_drawing({"drawing": "[]", "background": color}, FONT)
                 for color in ("red", "blue"))

    @patch("screen_video.subprocess.run")
    def test_input_limits_and_deadline_precede_ffmpeg(self, run):
        for seconds in (0, 11, True, 3.5, "3"):
            with self.assertRaises(ValueError):
                video.encode_mp4(self.red, seconds)
        # Missing PNG header, wrong dimensions or frame count.
        for frames in ([b"invalid"] * 25, [self.red[:16] + bytes(8)] * 25, [], [self.red] * 24, [self.red] * 26):
            with self.assertRaises(ValueError):
                video.encode_mp4(None, 1, frames=frames)
        with patch.object(video, "MAX_INPUT_BYTES", len(self.red)), self.assertRaisesRegex(ValueError, "总量"):
            video.encode_mp4(None, 1, frames=[self.red] * 25)
        with patch("screen_video.time.monotonic", side_effect=[1, 2, 3]), self.assertRaisesRegex(RuntimeError, "超时"):
            video.encode_mp4(None, 1, frames=[self.red] * 25, deadline=3)
        run.assert_not_called()

    @patch("screen_video.subprocess.run")
    def test_static_input_encoded_once_with_bounded_time_and_output(self, run):
        def write(cmd, **kw):
            self.assertEqual(kw["stdin"].read(), self.red)
            self.assertIn("tpad=stop_mode=clone:stop=249", cmd)
            self.assertTrue(kw["check"])
            Path(cmd[-1]).write_bytes(payload)

        run.side_effect = write
        with patch.object(video, "MAX_VIDEO_BYTES", len(CLIP)), patch("screen_video.time.monotonic", return_value=5.5):
            payload = CLIP
            self.assertEqual(video.encode_mp4(self.red, 10, deadline=7), CLIP)
            self.assertEqual(run.call_args.kwargs["timeout"], 1.5)
            for payload in (b"", CLIP + b"x"):
                with self.assertRaises(RuntimeError):
                    video.encode_mp4(self.red, 10, deadline=30)
                self.assertEqual(run.call_args.kwargs["timeout"], video.ENCODE_TIMEOUT)
        for error in (FileNotFoundError("hidden"), PermissionError("hidden"),
                      subprocess.TimeoutExpired("hidden", 1), subprocess.CalledProcessError(1, "hidden")):
            run.side_effect = error
            with self.assertRaises(RuntimeError) as caught:
                video.encode_mp4(self.red, 1)
            self.assertNotIn("hidden", str(caught.exception))
        self.assertFalse(any(Path(c.args[0][-1]).parent.exists() for c in run.call_args_list))

    @unittest.skipUnless(FFMPEG, "FFmpeg tools unavailable")
    def test_real_static_and_animated_mp4(self):
        for seconds, frames in ((3, None), (5, [self.red] * 25 + [self.blue] * 100)):
            data = video.encode_mp4(self.red, seconds, frames=frames)
            self.assertLess(data.index(b"moov"), data.index(b"mdat"))
            stream = probe(data)
            self.assertEqual((stream["codec_name"], stream["level"], stream["pix_fmt"]), ("h264", 31, "yuv420p"))
            self.assertIn("Baseline", stream["profile"])
            self.assertEqual((stream["width"], stream["height"], stream["r_frame_rate"]), (800, 480, "25/1"))
            self.assertEqual(int(stream["nb_read_frames"]), seconds * 25)
            pixels = subprocess.check_output(
                ["ffmpeg", "-v", "error", "-xerror", "-i", "pipe:0", "-vf", "scale=1:1",
                 "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"], input=data, timeout=10)
            self.assertEqual(len(pixels), seconds * 25 * 3)
            for index in (0, 24 * 3, 25 * 3 + (2 if frames else 0)):
                self.assertGreater(pixels[index], 200)


class Mp4Fixture(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.use = stack.enter_context
        self.use(patch.dict(os.environ, Q1_SCREEN_MODE="mp4", Q1_SCREEN_IMAGE_ORIGINS="", Q1_SCREEN_EFFECTS="",
                            Q1_SCREEN_SFTP_USER="screen", Q1_SCREEN_SFTP_DIR="/incoming", Q1_ROBOT_IP="192.0.2.1"))
        self.auth = Path(self.use(tempfile.TemporaryDirectory()))
        self.use(patch.object(transfer, "AUTH", self.auth))
        for name in ("id_ed25519", "known_hosts"):
            (self.auth / name).touch()
        self.deadline = time.monotonic() + 10
        self.screen = ScreenPlayer(93)
        self.request = self.screen._request = Mock(return_value={
            "accepted": True, "state": "accepted", "request_sent": True, "playback_completed": None})
        self.card = media.ScreenMediaCard(self.screen, {"mode": "image", "font_path": FONT})
        self.addCleanup(self.card.stop)
        self.send, self.service = self.card.dispatch, self.card.transfer


class ScreenTransferTests(Mp4Fixture):
    def publish(self):
        return self.service.publish(CLIP, self.deadline)

    @patch("screen_transfer.subprocess.run")
    def test_publish_pins_host_and_only_renames_after_matching_readback(self, run):
        def batch(command, **kw):
            if kw["cwd"]:
                folder = Path(kw["cwd"])
                self.assertEqual((folder / "clip.mp4").read_bytes(), CLIP)
                (folder / "check.mp4").write_bytes(payload)
            return subprocess.CompletedProcess(command, 0, b"")

        run.side_effect = batch
        payload = CLIP + b"x"
        self.assertRaisesRegex(RuntimeError, "校验", self.publish)
        self.assertEqual(run.call_count, 2)
        self.assertFalse(Path(run.call_args.kwargs["cwd"]).exists())
        run.reset_mock()
        payload = CLIP
        path = Path(self.publish())
        self.assertEqual(path.parent.as_posix(), "/home/user/motus_screen")
        self.assertTrue(transfer.MANAGED.fullmatch(path.name))
        listing, upload, rename = run.call_args_list
        cmd = listing.args[0]
        self.assertEqual(cmd[-1], "screen@192.0.2.1")
        for option in ("StrictHostKeyChecking=yes", "IdentitiesOnly=yes", "IdentityAgent=none",
                       "BatchMode=yes", "GlobalKnownHostsFile=/dev/null", f"UserKnownHostsFile={self.auth / 'known_hosts'}"):
            self.assertIn("-o" + option, cmd)
        self.assertEqual(listing.kwargs["input"], b"@cd /incoming\n@ls -ln\n")
        self.assertLessEqual(listing.kwargs["timeout"], 5)
        self.assertIn(b"@get ", upload.kwargs["input"])
        self.assertFalse(Path(upload.kwargs["cwd"]).exists())
        self.assertIn(f"@rename {path.stem}.part {path.name}\n".encode(), rename.kwargs["input"])

    @patch("screen_transfer.subprocess.run")
    def test_guards_before_transfer(self, run):
        for data in (b"", b"x" * (transfer.MAX_VIDEO_BYTES + 1)):
            self.assertRaises(ValueError, self.service.publish, data, self.deadline)
        for key, value in (("Q1_ROBOT_IP", "host"), ("Q1_SCREEN_SFTP_USER", "-oProxyCommand"),
                           ("Q1_SCREEN_SFTP_DIR", "/home"), ("Q1_SCREEN_SFTP_DIR", "/home/user"),
                           ("Q1_SCREEN_SFTP_DIR", "/a/../b"), ("Q1_SCREEN_SFTP_DIR", "/a\nrm x")):
            with patch.dict(os.environ, {key: value}), self.assertRaises(ValueError):
                self.publish()
        self.assertRaisesRegex(RuntimeError, "超时", self.service.publish, CLIP, time.monotonic() - 1)
        with patch.object(Path, "open", side_effect=AssertionError("opened credential")):
            self.service.validate_config()
        with patch.object(Path, "is_file", side_effect=PermissionError("private")):
            with self.assertRaisesRegex(RuntimeError, "SFTP") as err:
                self.publish()
            self.assertNotIn("private", str(err.exception))
        run.assert_not_called()

    @patch("screen_transfer.subprocess.run")
    def test_transfer_errors_are_sanitized_and_not_retried(self, run):
        for error in (subprocess.TimeoutExpired("private", 5), subprocess.CalledProcessError(1, "private"), OSError("private")):
            run.reset_mock()
            run.side_effect = error
            with self.assertRaises(RuntimeError) as caught:
                self.publish()
            self.assertNotIn("private", str(caught.exception))
            run.assert_called_once()
            self.assertFalse(self.service.lock.locked())

    @patch("screen_transfer.subprocess.run")
    def test_idle_sweep_skips_foreign_names_and_respects_capacity(self, run):
        now = int(time.time())
        old = f"motus-{now - transfer.RETENTION}-{'a' * 32}"
        current = [f"motus-{now}-{i:032x}.mp4" for i in range(transfer.MAX_CLIPS)]
        names = [old + ".mp4", old + ".part", "user.mp4", old + ".mp4.bak", "../" + old + ".part",
                 old + ".mp4 extra", "motus-0-deadbeef.part", *current]
        run.return_value.stderr = b""
        run.return_value.stdout = "".join(f"-rw-r--r-- ? 0 0 1 Dec 22 10:00 {n}\n" for n in names).encode()
        self.service.timer = timer = Mock()
        with patch("screen_transfer.threading.current_thread", return_value=timer):
            self.service._on_idle()
        self.assertIsNone(self.service.timer)
        self.assertEqual(run.call_args_list[1].kwargs["input"].decode(),
                         f"@cd /incoming\n-@rm {old}.mp4\n-@rm {old}.part\n")
        run.reset_mock()
        self.service._on_idle()
        run.assert_not_called()
        run.return_value.stdout = "".join(f"-rw-r--r-- ? 0 0 1 Dec 22 10:00 {n}\n" for n in current).encode()
        self.assertRaisesRegex(RuntimeError, "上限", self.publish)
        run.assert_called_once()

    @patch("screen_transfer.subprocess.run")
    def test_stop_during_upload_does_not_wait_for_io_or_start_rename(self, run):
        uploading, release = threading.Event(), threading.Event()

        def batch(command, **kw):
            if kw["cwd"]:
                uploading.set()
                release.wait(4)
                (Path(kw["cwd"]) / "check.mp4").write_bytes(CLIP)
            return subprocess.CompletedProcess(command, 0, b"")

        run.side_effect = batch
        with ThreadPoolExecutor(max_workers=2) as pool:
            sender = pool.submit(self.publish)
            try:
                self.assertTrue(uploading.wait(1))
                pool.submit(self.service.stop).result(timeout=1)
            finally:
                release.set()
            for operation in (sender.result, self.publish):
                self.assertRaisesRegex(RuntimeError, "关闭", operation)
        self.assertTrue(self.service.timer.finished.is_set())
        self.service._on_idle()
        self.assertEqual(run.call_count, 2)

    @patch("screen_transfer.subprocess.run")
    def test_only_regular_bounded_images_in_media_directory(self, run):
        base = transfer.PLAYER_DIR
        for name in ("../x.png", "x.png\nrm a.png", "-x.png", "x.png/a.png", "x.*", "x.mp4"):
            self.assertRaises(ValueError, self.service.read_picture, f"{base}/{name}", 100, self.deadline)
        run.assert_not_called()
        run.return_value.stderr = b""
        for mode, size in (("l", 4), ("d", 8), ("-", 0), ("-", 101)):
            run.reset_mock()
            run.return_value.stdout = f"{mode}rw-r--r-- ? 0 0 {size} Dec 22 10:00 a.png\n".encode()
            self.assertRaises(ValueError, self.service.read_picture, f"{base}/a.png", 100, self.deadline)
            run.assert_called_once()

    def test_mp4_schema(self):
        schema = self.card.get_tool()["inputSchema"]
        actions = schema["x-action-params"]
        completion = schema["x-completion"]
        self.assertEqual(set(completion["actions"]), {"draw", "show_image", "show_drawing", "show_text"})
        self.assertGreaterEqual(completion["timeout"], 18)
        for name in completion["actions"]:
            self.assertIn("duration_sec", actions[name]["params"])
        self.assertIn("animate", actions["draw"]["params"])
        shared = schema["properties"]["path"]["description"]
        image = actions["show_image"]["description"]
        video = actions["play_video"]["description"]
        self.assertIn(transfer.PLAYER_DIR, image)
        self.assertIn("HTTP(S)", image)
        self.assertNotIn("MP4", image + shared)
        self.assertIn("MP4", video)
        self.assertNotIn(transfer.PLAYER_DIR, video + shared)
        self.assertNotIn("HTTP", video + shared)
        self.assertIn('id="video-label">MP4', self.send("ui", {})["html"])

    @patch("screen_media.encode_mp4", return_value=CLIP)
    @patch("subprocess.run")
    def test_missing_credentials_only_block_preparation(self, run, _):
        key, hosts = self.auth / "id_ed25519", self.auth / "known_hosts"
        key.unlink()
        hosts.unlink()
        with patch.object(self.screen, "start") as start, patch("builtins.print") as log:
            self.card.start()
        start.assert_called_once()
        self.assertIn("mode=mp4", str(log.call_args_list))
        self.assertIn("Q1_SCREEN_AUTH_DIR", str(log.call_args_list))
        error = self.send("info", {})["sftp_config_error"]
        self.assertIn("Q1_SCREEN_AUTH_DIR", error)
        for present in (key, hosts):
            present.touch()
            self.assertEqual(self.send("draw", DRAW)["message"], error)
            present.unlink()
        self.request.assert_called_once_with("info", {})
        for action, args in (("play_video", {"path": "/opt/demo.mp4", "loop_count": 3}), ("reset", {})):
            self.assertTrue(self.send(action, args)["accepted"])
            self.request.assert_called_with(action, args)
        key.touch()
        hosts.touch()
        self.assertIsNone(self.send("info", {})["sftp_config_error"])
        os.environ["Q1_SCREEN_SFTP_USER"] = "invalid user"
        self.assertIn("SFTP", self.send("info", {})["sftp_config_error"])
        run.assert_not_called()

    def local_sftp(self, options=""):
        if not (SERVER and shutil.which("sftp") and shutil.which("prlimit")):
            self.skipTest("set Q1_TEST_SFTP_SERVER and install OpenSSH and prlimit")
        real_run = subprocess.run

        def local_run(cmd, **kwargs):
            if "sftp" in cmd:
                cmd = cmd[:cmd.index("sftp")] + ["sftp", "-D", SERVER + options, "-q", "-b", "-"]
            else:
                self.assertIn(cmd[0], ("ffmpeg", "ffprobe"))
            return real_run(cmd, **kwargs)

        remote = Path(self.use(tempfile.TemporaryDirectory(dir="/tmp")))
        os.environ["Q1_SCREEN_SFTP_DIR"] = str(remote)
        self.use(patch.object(subprocess, "run", local_run))
        return remote

    @patch.object(transfer, "MAX_CLIPS", 2)
    def test_failed_removal_still_counts_toward_capacity(self):
        remote = self.local_sftp(" -P remove")
        stale = remote / ("motus-1000000000-" + "a" * 32 + ".part")
        stale.touch()
        self.assertEqual((remote / Path(self.publish()).name).read_bytes(), CLIP)
        self.assertTrue(stale.exists())
        self.assertRaisesRegex(RuntimeError, "上限", self.publish)

    def test_unreadable_directory_is_not_free_space(self):
        remote = self.local_sftp(" -P readdir")
        self.assertRaisesRegex(RuntimeError, "SFTP", self.publish)
        self.assertFalse(list(remote.iterdir()))

    @patch.object(transfer, "MAX_CLIPS", 1)
    def test_real_openssh_subsystem_via_stdio(self):
        remote = self.local_sftp()
        (remote / ("motus-1000000000-" + "b" * 32 + ".part")).touch()
        other = remote / "keep me.mp4"
        other.touch()
        folder = remote / ("motus-1000000000-" + "c" * 32 + ".mp4")
        folder.mkdir()
        link = remote / ("motus-1000000000-" + "d" * 32 + ".mp4")
        link.symlink_to(other)
        clip = remote / Path(self.publish()).name
        self.assertEqual(set(remote.iterdir()), {other, clip, folder, link})
        self.assertEqual(clip.read_bytes(), CLIP)
        self.assertEqual(clip.stat().st_mode & 0o777, 0o644)
        (remote / "ok.png").write_bytes(b"img")
        (remote / "link.png").symlink_to("ok.png")
        self.assertEqual(self.service.read_picture(transfer.PLAYER_DIR + "/ok.png", 3, self.deadline), b"img")
        with self.assertRaises(ValueError):
            self.service.read_picture(transfer.PLAYER_DIR + "/link.png", 3, self.deadline)

    @unittest.skipUnless(FFMPEG, "FFmpeg tools unavailable")
    def test_real_animation_via_local_sftp_to_playemotion_spec(self):
        remote = self.local_sftp()
        with patch("screen_media.SYNC_WAIT", 12):
            self.assertTrue(self.send("draw", DRAW)["accepted"])
        self.request.assert_called_once()
        spec = playback_spec(*self.request.call_args.args)
        self.assertEqual((spec["type"], spec["emotion_ids"], spec["loop_count"]), ("file", [], 1))
        path, = spec["file_paths"]
        self.assertTrue(path.startswith(transfer.PLAYER_DIR + "/"))
        clip = remote / Path(path).name
        self.assertEqual(set(remote.iterdir()), {clip})
        stream = probe(clip.read_bytes())
        self.assertEqual((stream["codec_name"], stream["width"], stream["height"], stream["nb_read_frames"]),
                         ("h264", 800, 480, "25"))


class CardTests(Mp4Fixture):
    def setUp(self):
        super().setUp()
        self.bundle = DriverBundle([self.card])
        self.encode = self.use(patch.object(media, "encode_mp4", return_value=CLIP))
        self.upload = self.service.publish = Mock(return_value="/tmp/a.mp4")

    @patch("socket.socket.bind")
    def test_inputs_share_one_playback_path_without_http(self, bind):
        for args in (dict(DRAW, duration_sec=0), dict(DRAW, duration_sec=True), dict(DRAW, animate="yes")):
            self.assertFalse(self.send("draw", args)["request_sent"])
        self.encode.assert_not_called()
        picture = media.render_drawing(DRAW, FONT)
        read = self.use(patch.object(self.card.transfer, "read_picture", return_value=picture))
        for action, args in (("show_text", {"text": "你好，启元！"}), ("draw", DRAW),
                             ("show_image", {"path": transfer.PLAYER_DIR + "/input.png"}),
                             ("show_drawing", {"image_base64": base64.b64encode(picture).decode()})):
            self.assertTrue(self.send(action, dict(args, loop_count=0))["accepted"])
            self.assertEqual(self.screen.last_request["action"], action)
            self.assertEqual(self.request.call_args.args, ("play_video", {"path": "/tmp/a.mp4", "loop_count": 1}))
            encoded = self.encode.call_args
            self.upload.assert_called_with(CLIP, encoded.kwargs["deadline"])
            self.assertEqual(encoded.args[1], 1 if action == "draw" else 5)
            if action == "draw":
                frames = list(encoded.kwargs["frames"])
                self.assertEqual(len(frames), 25)
                self.assertNotEqual(frames[0], frames[10])
                self.assertEqual(frames[-1], picture)
            else:
                self.assertTrue(encoded.args[0].startswith(b"\x89PNG"))
        self.assertEqual(self.upload.call_count, 4)
        read.assert_called_once()
        bind.assert_not_called()

    @contextmanager
    def blocked(self, target, *, join=True, result=CLIP):
        worker, release = Future(), threading.Event()

        def wait(*args, **kw):
            worker.set_result(threading.current_thread())
            if not release.wait(4):
                raise RuntimeError("上传失败")
            return result

        with patch("screen_media.SYNC_WAIT", .03), patch(target, side_effect=wait) as call:
            try:
                yield call, worker
            finally:
                release.set()
                if join:
                    worker.result(timeout=1).join(2)

    def pending(self, **args):
        reply = self.bundle.dispatch("screen_media", {"action": "draw", "drawing": "[]", **args})
        self.assertEqual(reply["state"], "pending")
        return reply

    @patch("common.snapshot_archive.acp_notify")
    def test_missing_response_sent_does_not_retain_finished_work(self, notify):
        with self.blocked("screen_media.encode_mp4"):
            reply = self.send("draw", DRAW)
        result = self.send("info", {"action_id": reply["action_id"]})
        self.assertTrue(result["accepted"])
        self.assertFalse(self.card._inflight)
        notify.assert_not_called()

    @patch("common.snapshot_archive.acp_notify")
    def test_acp_default_without_runtime_metadata(self, notify):
        with self.blocked("screen_media.encode_mp4"):
            reply = self.send("draw", DRAW)
            self.assertNotIn("submission_id", reply)
            self.card.response_sent(reply["action_id"])
        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[:2], (reply["action_id"], "completed"))
        self.assertFalse(self.card._inflight)

    @patch("common.snapshot_archive.acp_notify")
    def test_failure_waits_for_mcp_reply_and_never_replays(self, notify):
        for outcome in ("error", "rejected", "unknown"):
            self.upload.reset_mock()
            notify.reset_mock()
            self.request.reset_mock()
            self.request.return_value = {"state": outcome, "request_sent": True, "playback_completed": None,
                                         "accepted": False if outcome == "rejected" else None}
            self.upload.side_effect = RuntimeError("SFTP unavailable") if outcome == "error" else None
            with self.blocked("screen_media.encode_mp4"):
                pending = self.pending()
                spec = self.card.get_tool()["inputSchema"]["x-completion"]
                self.assertEqual(pending["expected_duration_s"] + spec["grace"], 30)
                token, = marked_strings(pending)
            result = self.card._marks[str(token)].result(timeout=2)
            self.assertEqual((result["state"], result["requested_action"]), (outcome, "draw"))
            self.assertIsNone(result["playback_completed"])
            notify.assert_not_called()
            self.bundle.action_response_sent(token)
            self.bundle.action_response_sent(token)
            notify.assert_called_once_with(str(token), "error", result, "screen_media", verify_ack=True)
            self.upload.assert_called_once()
            self.assertEqual(self.request.call_count, 0 if outcome == "error" else 1)

    @patch("screen_media.HISTORY_SIZE", 1)
    def test_history_expires_in_completion_order(self):
        with self.blocked("screen_media.encode_mp4") as (_, worker):
            first = self.pending(_screen_poll=True)
            worker.result(timeout=1)
            with self.blocked("screen_player.ScreenPlayer.submit", result={"state": "busy"}):
                second = self.pending(_screen_poll=True)
            self.assertEqual(self.send("info", second)["state"], "busy")
            self.assertEqual(self.send("info", first), first)
        self.assertTrue(self.send("info", first)["accepted"])
        self.assertEqual(self.send("info", second)["state"], "error")

    @patch("screen_media.HISTORY_SIZE", 1)
    def test_polling_history_without_acp(self):
        tokens = []
        image = base64.b64encode(media.render_drawing(DRAW, FONT)).decode()
        for args in ({}, dict(action="show_drawing", image_base64=image), None):
            with self.blocked("screen_media.encode_mp4"):
                reply = (self.send("draw", dict(DRAW, _screen_poll=True)) if args is None
                         else self.pending(_screen_poll=True, **args))
                self.assertNotIn("action_id", reply)
                tokens.append(reply["submission_id"])
                query = {"submission_id": tokens[-1]}
                self.assertEqual(self.send("info", query), reply)
            result = self.send("info", query)
            self.assertTrue(result["accepted"])
            self.assertEqual(result["submission_id"], tokens[-1])
            self.assertNotIn("action_id", result)
            self.assertFalse(marked_strings([reply, result]))
        self.assertFalse(self.card._inflight)
        for invalid in (dict(submission_id=tokens[0]), dict(submission_id=[]), dict(action_id=tokens[-1]),
                        dict(query, action_id="other")):
            self.assertEqual(self.send("info", invalid)["state"], "error")
        self.assertEqual(self.request.call_count, 3)

    @patch("screen_media.SHUTDOWN_GRACE", .05)
    @patch("common.snapshot_archive.acp_notify")
    def test_shutdown_bounds_encoder_and_prevents_late_upload(self, notify):
        with self.blocked("screen_media.encode_mp4") as (_, worker):
            pending = self.pending()
            self.assertTrue(worker.result(timeout=1).daemon)
            self.bundle.action_response_sent(pending["action_id"])
            with ThreadPoolExecutor(1) as pool, patch("builtins.print") as log:
                pool.submit(self.card.stop).result(timeout=1)
            log.assert_called_once_with("[screen_media] shutdown with 1 unfinished submissions", flush=True)
            with patch("screen_media.threading.Thread.start") as start:
                self.assertFalse(self.send("draw", DRAW)["request_sent"])
                start.assert_not_called()
        notify.assert_called_once()
        result = self.send("info", pending)
        self.assertEqual(result["state"], "error")
        self.assertIs(result["request_sent"], False)
        self.upload.assert_not_called()
        self.request.assert_not_called()

    def test_shutdown_waits_for_delivery_outside_lock(self):
        with self.blocked("common.snapshot_archive.acp_notify") as (post, posting):
            with self.blocked("screen_media.encode_mp4", join=False):
                self.bundle.action_response_sent(self.pending()["action_id"])
            posting.result(timeout=1)
            # Simulate slow player teardown without delaying the ACP callback itself.
            with patch.object(media, "time") as clock:
                clock.monotonic.side_effect = lambda: 10 if self.screen.closed.is_set() else 0
                shutdown = self.use(ThreadPoolExecutor(1)).submit(self.card.stop)
                self.assertTrue(self.screen.closed.wait(1))
                self.assertRaises(TimeoutError, shutdown.result, timeout=.05)
        shutdown.result(timeout=1)
        self.assertEqual(post.call_args.args[1], "completed")
        post.assert_called_once()
        self.request.assert_called_once()

    @patch("screen_media.SYNC_WAIT", 0)
    def test_image_origin_and_size_limits(self):
        picture, seen = media.render_drawing(DRAW, FONT), []

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                seen.append(self.path)
                self.send_response(302 if self.path == "/redirect" else 200)
                self.send_header("Location", "/ok")
                self.end_headers()
                self.wfile.write(picture)

            def log_message(self, *_):
                pass

        server = self.use(ThreadingHTTPServer(("127.0.0.1", 0), Handler))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.shutdown)
        origin = f"http://127.0.0.1:{server.server_port}"
        for path in ("/no", "/redirect", "/large", "/ok?rev=1"):
            with patch.object(media, "MAX_IMAGE_BYTES", 50 if path == "/large" else len(picture)):
                reply = self.send("show_image", {"path": origin + path})
                if reply["state"] == "pending":
                    reply = self.card._marks[reply["action_id"]].result(timeout=media.SUBMISSION_SECONDS)
                self.assertEqual(reply["request_sent"], path.startswith("/ok"))
            os.environ["Q1_SCREEN_IMAGE_ORIGINS"] = origin
        self.assertEqual(seen, ["/redirect", "/large", "/ok?rev=1"])
        self.request.assert_called_once()
        with patch("subprocess.run", side_effect=subprocess.TimeoutExpired("fetch", 4)) as run:
            with self.assertRaisesRegex(RuntimeError, "超时"):
                media.fetch_picture(origin + "/a.png?private", 100, time.monotonic() + 1)
            self.assertLessEqual(run.call_args.kwargs["timeout"], 1)
            self.assertNotIn("private", str(run.call_args.args))
