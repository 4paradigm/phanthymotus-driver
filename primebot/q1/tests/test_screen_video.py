"""Offline Q1 encoder tests. Real FFmpeg tests exercise the installed codec."""
from io import BytesIO
import json
from pathlib import Path
import shutil
import subprocess
import sys
import unittest
from unittest.mock import patch

from PIL import Image

Q1 = Path(__file__).resolve().parents[1]
if str(Q1) not in sys.path:
    sys.path.insert(0, str(Q1))

import screen_video as video


def png(color, size=(800, 480)):
    data = BytesIO()
    Image.new("RGB", size, color).save(data, format="PNG")
    return data.getvalue()


class VideoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.red = png("red")
        cls.blue = png("blue")

    @patch("screen_video.subprocess.run")
    def test_reject_bad_input_before_ffmpeg(self, run):
        for seconds in (0, 11, True, 3.5, "3"):
            with self.assertRaises(ValueError):
                video.encode_mp4(self.red, seconds)
        for frame in (b"not a PNG", png("black", (480, 800))):
            with self.assertRaises(ValueError):
                video.encode_mp4(frame, 1)
        for count in (0, 24, 26):
            with self.assertRaises(ValueError):
                video.encode_mp4(self.red, 1, frames=[self.red] * count)
        with patch.object(video, "MAX_INPUT_BYTES", len(self.red)):
            with self.assertRaises(ValueError):
                video.encode_mp4(self.red, 1, frames=[self.red] * 25)
        run.assert_not_called()

    def test_static_decoded_once_and_temporary_files_removed(self):
        encoded = b"\0\0\0 ftypisom"

        def fake(cmd, **options):
            self.assertEqual(options["stdin"].read(), self.red)
            self.assertIn("tpad=stop_mode=clone:stop=249", cmd)
            self.assertTrue(options["check"])
            self.assertGreater(options["timeout"], 0)
            Path(cmd[-1]).write_bytes(encoded)

        with patch("screen_video.subprocess.run", side_effect=fake) as run:
            self.assertEqual(video.encode_mp4(self.red, 10), encoded)
            self.assertFalse(Path(run.call_args.args[0][-1]).parent.exists())

    def test_reject_empty_and_oversized_output(self):
        for payload in (b"", b"\0\0\0 ftypisom"):
            with patch.object(video, "MAX_VIDEO_BYTES", 10), patch(
                "screen_video.subprocess.run",
                side_effect=lambda cmd, **opts: Path(cmd[-1]).write_bytes(payload),
            ) as run:
                with self.assertRaises(RuntimeError):
                    video.encode_mp4(self.red, 2)
                self.assertFalse(Path(run.call_args.args[0][-1]).parent.exists())

    def test_errors_are_bounded_and_do_not_expose_paths(self):
        for error in (FileNotFoundError("hidden"), PermissionError("hidden"),
                      subprocess.TimeoutExpired(["hidden"], 1),
                      subprocess.CalledProcessError(1, ["hidden"])):
            with patch("screen_video.subprocess.run", side_effect=error) as run:
                with self.assertRaises(RuntimeError) as caught:
                    video.encode_mp4(self.red, 1)
                self.assertNotIn("hidden", str(caught.exception))
                self.assertFalse(Path(run.call_args.args[0][-1]).parent.exists())

    @patch("screen_video.subprocess.run")
    def test_deadline_covers_frames_and_encoding(self, run):
        with patch("screen_video.time.monotonic", side_effect=[1, 2, 3]):
            with self.assertRaisesRegex(RuntimeError, "超时"):
                video.encode_mp4(None, 1, frames=[self.red] * 25, deadline=3)
        run.assert_not_called()
        run.side_effect = subprocess.TimeoutExpired(["ffmpeg"], 1)
        with patch("screen_video.time.monotonic", return_value=5.5):
            with self.assertRaisesRegex(RuntimeError, "超时"):
                video.encode_mp4(self.red, 1, deadline=7)
            self.assertEqual(run.call_args.kwargs["timeout"], 1.5)
            with self.assertRaisesRegex(RuntimeError, "超时"):
                video.encode_mp4(self.red, 1, deadline=30)
            self.assertEqual(run.call_args.kwargs["timeout"], video.ENCODE_TIMEOUT)

    @unittest.skipUnless(shutil.which("ffmpeg") and shutil.which("ffprobe"), "FFmpeg tools unavailable")
    def test_real_static_and_animated_mp4(self):
        frames = (self.red if i < 25 else self.blue for i in range(125))
        for seconds, sequence in ((3, None), (5, frames)):
            data = video.encode_mp4(self.red, seconds, frames=sequence)
            self.assertLess(data.index(b"moov"), data.index(b"mdat"))
            details = subprocess.check_output(
                ["ffprobe", "-v", "error", "-count_frames", "-show_streams", "-of", "json", "pipe:0"],
                input=data, timeout=10)
            stream, = json.loads(details)["streams"]
            self.assertEqual((stream["codec_name"], stream["level"], stream["pix_fmt"]),
                             ("h264", 31, "yuv420p"))
            self.assertIn("Baseline", stream["profile"])
            self.assertEqual((stream["width"], stream["height"], stream["r_frame_rate"]),
                             (800, 480, "25/1"))
            self.assertEqual(int(stream["nb_read_frames"]), seconds * 25)
            # Decode one RGB pixel per frame to check colour and the change at one second.
            pixels = subprocess.check_output(
                ["ffmpeg", "-v", "error", "-xerror", "-i", "pipe:0", "-vf", "scale=1:1",
                 "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"], input=data, timeout=10)
            self.assertEqual(len(pixels), seconds * 25 * 3)
            self.assertGreater(pixels[0], 200)
            self.assertGreater(pixels[24 * 3], 200)
            self.assertGreater(pixels[25 * 3 + (2 if sequence else 0)], 200)


if __name__ == "__main__":
    unittest.main()
