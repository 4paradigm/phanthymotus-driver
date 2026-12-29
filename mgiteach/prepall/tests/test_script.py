import io
import json
import sys
from concurrent.futures import ThreadPoolExecutor
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import yaml

here = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(here), str(here.parents[1])]
from common import file_intake
from experiment_script import ScriptCard, serve_script_upload


class ScriptTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        self.enterContext(patch.object(file_intake, "DEFAULT_BASE_DIR", str(self.root)))
        self.enterContext(patch.object(file_intake, "access_token", return_value="test"))
        self.card = ScriptCard()

    def upload(self, folder, content, name="实验.txt"):
        body = (f'--test\r\nContent-Disposition: form-data; name="subdir"\r\n\r\n{folder}\r\n'
                f'--test\r\nContent-Disposition: form-data; name="file"; filename="{name}"\r\n'
                f'\r\n{content}\r\n--test--\r\n').encode()
        handler = Mock(path="/file/upload", rfile=io.BytesIO(body), wfile=io.BytesIO())
        handler.headers = {"Content-Type": "multipart/form-data; boundary=test",
                           "Content-Length": str(len(body)), "X-Access-Token": "test"}
        self.assertTrue(serve_script_upload(handler))
        return handler.send_response.call_args.args[0], json.loads(handler.wfile.getvalue())

    def test_script_mount_matches_upload_directory(self):
        service = yaml.safe_load((here / "deploy/service.yml").read_text())["mgiteach-prepall"]
        self.assertIn("FILE_INTAKE_DIR=/work/uploads", service["environment"])
        self.assertIn("/opt/phanthy-motus/data/prepall-scripts:/work/uploads", service["volumes"])
        self.assertIn("/opt/phanthy-motus/data/prepall-history:/var/lib/prepall", service["volumes"])

    def test_existing_upload_available_to_fresh_card(self):
        status, saved = self.upload("script-1", "original")
        self.assertEqual(status, 200)
        self.card.stop()
        fresh = ScriptCard()
        receipt = fresh.dispatch("check_upload", {"script_file": saved["path"]})
        self.assertEqual(Path(receipt["path"]).read_bytes(), b"original")
        self.assertEqual(self.upload("script-2", "replacement")[0], 409)

    def test_receipt_and_same_name(self):
        self.assertEqual(self.card.get_tool()["type"], "actuator")
        field = self.card.get_tool()["inputSchema"]["properties"]["script_file"]
        self.assertEqual(field["uploadTo"], "mcp")
        self.assertTrue(field["x-drop-file"])
        status, first = self.upload("script-1", "abc")
        self.assertEqual(status, 200, first)
        status, second = self.upload("script-2", "new")
        self.assertEqual(status, 409)
        self.assertIn("同名", second["error"])
        self.assertEqual(self.upload("script-3", "new", "实验 (2).txt")[0], 200)
        self.assertEqual(Path(first["path"]).read_bytes(), b"abc")
        receipt = self.card.dispatch("check_upload", {"script_file": first["path"]})
        self.assertEqual(receipt["bytes"], 3)
        self.assertEqual(receipt["name"], "实验.txt")

    def test_old_upload_survives_and_blocks_case_variants(self):
        old = self.root / "2001-01-01" / "script-legacy" / "Test.txt"
        old.parent.mkdir(parents=True)
        old.write_bytes(b"original")
        self.assertEqual(self.upload("script-a", "new")[0], 200)
        self.assertEqual(self.upload("script-b", "new", "TEST.TXT")[0], 409)
        self.assertEqual(old.read_bytes(), b"original")

    def test_concurrent_uploads(self):
        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(lambda i: self.upload(f"script-{i}", str(i)), range(4)))
        self.assertEqual(sorted(code for code, _ in results), [200, 409, 409, 409])
        self.assertEqual(len(list(self.root.rglob("实验.txt"))), 1)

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
