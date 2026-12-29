import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

here = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(here), str(here.parents[1])]
from common import file_intake
from experiment_script import ScriptCard


class ScriptTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        self.enterContext(patch.object(file_intake, "DEFAULT_BASE_DIR", str(self.root)))
        self.card = ScriptCard()

    def upload(self, folder, content):
        body = (f'--test\r\nContent-Disposition: form-data; name="subdir"\r\n\r\n{folder}\r\n'
                '--test\r\nContent-Disposition: form-data; name="file"; filename="实验.txt"\r\n'
                f'\r\n{content}\r\n--test--\r\n').encode()
        return file_intake.handle_upload(
            {"Content-Type": "multipart/form-data; boundary=test"}, body, str(self.root),
            token="", provided_token="")

    def test_receipt_and_same_name(self):
        self.assertEqual(self.card.get_tool()["type"], "actuator")
        field = self.card.get_tool()["inputSchema"]["properties"]["script_file"]
        self.assertEqual(field["uploadTo"], "mcp")
        self.assertTrue(field["x-drop-file"])
        status, first = self.upload("script-1", "abc")
        self.assertEqual(status, 200, first)
        _, second = self.upload("script-2", "new")
        self.assertNotEqual(first["path"], second["path"])
        self.assertEqual(Path(first["path"]).read_bytes(), b"abc")
        receipt = self.card.dispatch("check_upload", {"script_file": first["path"]})
        self.assertEqual(receipt["bytes"], 3)
        self.assertEqual(receipt["name"], "实验.txt")

    def test_invalid_uploads(self):
        self.assertEqual(self.upload("script-1", "")[0], 400)
        _, data = self.upload("script-2", "abc")
        path = Path(data["path"])
        link = path.with_name("link")
        link.symlink_to(path)
        for invalid in (None, "", __file__, str(link), str(path.parent), str(path.with_name("missing"))):
            with self.assertRaises(ValueError):
                self.card.dispatch("check_upload", {"script_file": invalid})
        with self.assertRaises(ValueError):
            self.card.dispatch("run", {"script_file": str(path)})
