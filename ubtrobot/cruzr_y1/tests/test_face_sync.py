"""The driver's startup task for the face images: install only the missing ones."""
import hashlib
import os
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import face
from face import EMOTION_EXPRESSIONS, inspect_mp4, sync_builtin_expressions


def box(kind, payload):
    return (len(payload) + 8).to_bytes(4, "big") + kind + payload


def mp4(width=480, height=480, timescale=30, frames=120, codec=b"avc1", tracks=1):
    sample = box(codec, bytes(8) + bytes(16) + width.to_bytes(2, "big") + height.to_bytes(2, "big") + bytes(20))
    stsd = box(b"stsd", bytes(4) + b"\x00\x00\x00\x01" + sample)
    stbl = box(b"stbl", stsd)
    minf = box(b"minf", stbl)
    mdhd = box(b"mdhd", bytes(12) + timescale.to_bytes(4, "big") + frames.to_bytes(4, "big"))
    trak = box(b"trak", box(b"mdia", mdhd + minf))
    return box(b"ftyp", b"isom" + bytes(4)) + box(b"moov", trak * tracks) + box(b"mdat", bytes(16))


class FakeBoard:
    def __init__(self, files, fail=None, fail_on=None):
        self.files = files
        self.fail = fail
        self.fail_on = fail_on
        self.calls = []

    def __call__(self, step, *arguments, data=None, deadline=None):
        self.calls.append((step, arguments, data))
        if self.fail is not None and (self.fail_on is None or self.fail_on == step):
            raise self.fail
        if step == "files":
            return {"ok": True, "files": list(self.files), "installed": [], "screen": {"by": "usb_type"}}
        if step == "upload":
            return {"ok": True, "name": arguments[0], "sha256": arguments[1], "bytes": len(data)}
        raise AssertionError(step)


class SyncTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.image = os.path.join(self.folder.name, "face_expressions")
        os.makedirs(self.image)
        self.patch_dir = patch.object(face, "EXPRESSION_DIR", self.image)
        self.patch_dir.start()
        self.addCleanup(self.patch_dir.stop)

    def put_image(self, name, data=None):
        with open(os.path.join(self.image, name + ".mp4"), "wb") as handle:
            handle.write(mp4() if data is None else data)

    def run_with_board(self, board):
        with patch.object(face, "run_on_board", board):
            return sync_builtin_expressions()

    def test_a_complete_screen_needs_no_upload(self):
        board = FakeBoard(EMOTION_EXPRESSIONS)
        result = self.run_with_board(board)
        self.assertEqual(("completed", [], []), (result["state"], result["missing"], result["installed"]))
        self.assertEqual(["files"], [call[0] for call in board.calls])

    def test_only_the_missing_image_is_installed(self):
        board = FakeBoard([name for name in EMOTION_EXPRESSIONS if name != "happy"])
        self.put_image("happy")
        result = self.run_with_board(board)
        self.assertEqual(("completed", ["happy"], ["happy"]),
                         (result["state"], result["missing"], result["installed"]))
        steps = [call for call in board.calls if call[0] == "upload"]
        self.assertEqual([("upload", ("happy", hashlib.sha256(mp4()).hexdigest()), mp4())], steps)

    def test_a_missing_image_or_a_bad_video_is_reported_and_other_names_continue(self):
        board = FakeBoard([name for name in EMOTION_EXPRESSIONS if name not in ("happy", "sad")])
        self.put_image("happy", data=b"RIFF" + bytes(64))
        self.put_image("sad")
        result = self.run_with_board(board)
        self.assertEqual("partial", result["state"])
        self.assertEqual(["sad"], result["installed"])
        self.assertEqual(["happy"], [item["name"] for item in result["failed"]])
        self.assertTrue(result["failed"][0]["error"].startswith("face_file_"))

    def test_a_missing_local_file_is_not_sent_to_the_board(self):
        board = FakeBoard([name for name in EMOTION_EXPRESSIONS if name != "happy"])
        result = self.run_with_board(board)
        self.assertEqual("partial", result["state"])
        self.assertEqual([], result["installed"])
        self.assertEqual([{"name": "happy", "error": "face_image_unreadable:happy"}], result["failed"])
        self.assertFalse([call for call in board.calls if call[0] == "upload"])

    def test_a_board_that_cannot_be_asked_stops_the_fill(self):
        board = FakeBoard([name for name in EMOTION_EXPRESSIONS if name != "happy"], fail=face.BoardError("driver_key_missing"))
        self.put_image("happy")
        result = self.run_with_board(board)
        self.assertEqual("error", result["state"])
        self.assertIn("face_board_failed:driver_key_missing", result["error"])
        self.assertFalse([call for call in board.calls if call[0] == "upload"])

    def test_an_upload_failure_after_a_good_login_is_kept_as_a_failed_name(self):
        board = FakeBoard([name for name in EMOTION_EXPRESSIONS if name != "happy"],
                          fail=face.AgentError("screen_push_failed"), fail_on="upload")
        self.put_image("happy")
        result = self.run_with_board(board)
        self.assertEqual(("partial", ["happy"]), (result["state"], [item["name"] for item in result["failed"]]))
        self.assertIn("face_screen_push_failed", result["failed"][0]["error"])

    def test_an_image_that_is_not_square_is_refused(self):
        board = FakeBoard([name for name in EMOTION_EXPRESSIONS if name != "happy"])
        self.put_image("happy", data=mp4(width=640, height=480))
        result = self.run_with_board(board)
        self.assertEqual("face_file_must_be_square", result["failed"][0]["error"])


class ImageFileTests(unittest.TestCase):
    def test_accepts_a_square_h264_clip(self):
        details = inspect_mp4(mp4())
        self.assertEqual((480, 480, 4.0), (details["width"], details["height"], details["duration_s"]))
        self.assertEqual(848, inspect_mp4(mp4(width=848, height=848))["width"])


class DriverStartupTests(unittest.TestCase):
    def test_the_driver_starts_the_sync_when_the_face_card_is_enabled(self):
        import main
        config = {"plugins": {"face": {"enabled": True}}}
        with patch.object(main, "load_config", return_value=config), \
                patch.object(main, "start_face_sync") as sync, \
                patch.object(main, "ReaderProcess") as reader, \
                patch.object(main, "run_driver") as run:
            main.main()
            self.assertEqual(1, sync.call_count)
            reader.assert_called_once_with(config)
            self.assertEqual(config, run.call_args.kwargs["config"])

    def test_a_disabled_face_card_does_not_start_the_sync(self):
        import main
        config = {"plugins": {"face": {"enabled": False}}}
        with patch.object(main, "load_config", return_value=config), \
                patch.object(main, "start_face_sync") as sync, \
                patch.object(main, "ReaderProcess", MagicMock()), \
                patch.object(main, "run_driver"):
            main.main()
            sync.assert_not_called()


if __name__ == "__main__":
    unittest.main()
