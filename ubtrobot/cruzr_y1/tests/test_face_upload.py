"""The face card's upload action: install one of the fifteen emotion clips.

The motion board is replaced by a fake step, and no upload ever reaches the
screen from here.
"""
import hashlib
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import face
from face import EMOTION_EXPRESSIONS, FacePlugin, inspect_mp4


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


def worker(safety=None):
    result, calls = Mock(), []

    def call(method, **params):
        calls.append((method, params))
        if method == "face.status":
            return {"expressing": "idle"}
        if method == "estop.latest":
            if isinstance(safety, Exception):
                raise safety
            return {"screen_clear": True} if safety is None else safety
        return {"accepted": True}

    result.call.side_effect = call
    result.calls = calls
    return result


class FakeBoard:
    def __init__(self):
        self.seen = []
        self.fail = None

    def __call__(self, step, *arguments, data=None, deadline=None):
        self.seen.append((step, arguments, data))
        if self.fail is not None:
            raise self.fail
        if step == "upload":
            return {"ok": True, "name": arguments[0], "sha256": arguments[1], "bytes": len(data)}
        raise AssertionError(step)


class UploadTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.board = FakeBoard()
        self.patches = [
            patch.object(face, "UPLOAD_DIR", self.folder.name),
            patch.object(face, "run_on_board", self.board),
        ]
        for item in self.patches:
            item.start()
            self.addCleanup(item.stop)

    def clip(self, name="happy.mp4", data=None):
        path = os.path.join(self.folder.name, name)
        with open(path, "wb") as handle:
            handle.write(mp4() if data is None else data)
        return path

    def card(self, safety=None):
        return FacePlugin({}, worker(safety))

    def test_the_tool_offers_upload_with_only_the_emotion_names(self):
        tool = self.card().get_tool()
        self.assertIn("upload", tool["inputSchema"]["x-action-params"])
        self.assertEqual(list(EMOTION_EXPRESSIONS), tool["inputSchema"]["properties"]["name"]["enum"])
        self.assertEqual(("file", "mcp"), (tool["inputSchema"]["properties"]["file"]["format"],
                                           tool["inputSchema"]["properties"]["file"]["uploadTo"]))

    def test_upload_sends_the_clip_to_the_board_and_shows_it(self):
        path = self.clip()
        card = self.card()
        result = card.dispatch("upload", {"file": path, "name": "happy"})
        self.assertEqual(("completed", "happy", True), (result["state"], result["expression"], result["shown"]))
        self.assertEqual(("upload", ("happy", hashlib.sha256(mp4()).hexdigest()), mp4()), self.board.seen[0])
        self.assertEqual(1, len(self.board.seen))
        self.assertEqual(("face.express", {"expression": "happy"}), card.worker.calls[-1])

    def test_upload_derives_the_target_from_the_filename(self):
        path = self.clip("happy.mp4")
        result = self.card().dispatch("upload", {"file": path})
        self.assertEqual(("completed", "happy"), (result["state"], result["expression"]))
        self.assertEqual("happy", self.board.seen[0][1][0])

    def test_upload_rejects_names_and_files_outside_the_card_before_any_login(self):
        path = self.clip()
        card = self.card()
        cases = [
            ({"file": path, "name": "default"}, "face_name_not_uploadable"),
            ({"file": path, "name": "zz_new"}, "face_name_not_uploadable"),
            ({"file": path, "name": "Bad-Name"}, "face_name_not_uploadable"),
            ({"file": "/etc/passwd", "name": "happy"}, "face_file_path_invalid"),
            ({"file": path + ".missing", "name": "happy"}, "face_file_unreadable"),
        ]
        for args, message in cases:
            with self.subTest(args=args):
                self.assertTrue(card.dispatch("upload", args)["error"].startswith(message))
        for data in (b"RIFF" + bytes(64), mp4(width=640, height=480), mp4(frames=301)):
            with self.subTest(data=data[:8]):
                self.assertEqual("error", card.dispatch("upload", {"file": self.clip("bad.mp4", data), "name": "happy"})["state"])
        self.assertEqual([], self.board.seen)

    def test_upload_still_installs_when_safety_blocks_the_switch(self):
        path = self.clip()
        card = self.card({"screen_clear": False, "estop": True, "fault": False})
        result = card.dispatch("upload", {"file": path, "name": "happy"})
        self.assertEqual(("completed", False), (result["state"], result["shown"]))
        self.assertTrue(result["warning"].startswith("face_not_shown:face_safety_"))
        self.assertEqual(1, len(self.board.seen))
        self.assertNotIn("face.express", [method for method, _ in card.worker.calls])

    def test_board_failures_keep_the_card_error_shape(self):
        path = self.clip()
        cases = [
            (face.BoardError("driver_key_missing"), "face_board_failed:driver_key_missing"),
            (face.BoardError("driver_key_not_authorized"), "face_board_failed:driver_key_not_authorized"),
            (face.BoardError("board_unreachable"), "face_board_failed:board_unreachable"),
            (face.BoardError("board_did_not_answer"), "face_board_failed:board_did_not_answer"),
            (face.AgentError("screen_verify_failed"), "face_screen_verify_failed"),
            (face.AgentError("screen_not_found:no_device_connected"), "face_screen_not_found:no_device_connected"),
        ]
        for failure, message in cases:
            with self.subTest(failure=failure):
                self.board.fail = failure
                result = self.card().dispatch("upload", {"file": path, "name": "happy"})
                self.assertEqual(("error", message), (result["state"], result["error"]))


class MpegTests(unittest.TestCase):
    def test_accepts_a_square_h264_clip(self):
        details = inspect_mp4(mp4())
        self.assertEqual((480, 480, 4.0), (details["width"], details["height"], details["duration_s"]))
        self.assertEqual(848, inspect_mp4(mp4(width=848, height=848))["width"])


class UploadEndpointTests(unittest.TestCase):
    def test_the_shared_runtime_still_forwards_the_upload_limit(self):
        import ast
        source = Path(__file__).resolve().parents[3] / "common" / "vendor_runtime.py"
        calls = [node for node in ast.walk(ast.parse(source.read_text(encoding="utf-8")))
                 if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "make_handler"]
        self.assertIn("upload_max_bytes", [keyword.arg for call in calls for keyword in call.keywords])

    def test_this_driver_opens_the_upload_endpoint(self):
        import ast
        module = ast.parse((Path(__file__).resolve().parent.parent / "main.py").read_text(encoding="utf-8"))
        limit = next(node.value for node in module.body if isinstance(node, ast.Assign)
                     and any(isinstance(target, ast.Name) and target.id == "MAX_UPLOAD_BYTES" for target in node.targets))
        self.assertEqual(4 * 1024 * 1024, eval(compile(ast.Expression(limit), "<main.py>", "eval"), {"__builtins__": {}}))
        calls = [keyword.value.id for node in ast.walk(module) if isinstance(node, ast.Call)
                 and isinstance(node.func, ast.Name) and node.func.id == "run_driver"
                 for keyword in node.keywords if keyword.arg == "upload_max_bytes"]
        self.assertEqual(["MAX_UPLOAD_BYTES"], calls)


if __name__ == "__main__":
    unittest.main()
