import io
import json
import sys
from queue import Queue
from urllib.parse import parse_qs, urlsplit
from concurrent.futures import ThreadPoolExecutor
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import yaml

here = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(here), str(here.parents[1])]
from common import file_intake
from device import ISWClient, ISWDevice
from common.vendor_runtime import make_handler
from experiment_script import SCRIPT_MAX_BYTES, ScriptCard, store_script


class ScriptTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        for patcher in (
            patch.object(file_intake, "DEFAULT_BASE_DIR", str(self.root)),
            patch.object(file_intake, "access_token", return_value="test"),
        ):
            patcher.start()
            self.addCleanup(patcher.stop)
        self.card = ScriptCard()

    def upload(self, folder, content, name="实验.py"):
        body = (f'--test\r\nContent-Disposition: form-data; name="subdir"\r\n\r\n{folder}\r\n'
                f'--test\r\nContent-Disposition: form-data; name="file"; filename="{name}"\r\n'
                f'\r\n{content}\r\n--test--\r\n').encode()
        handler = Mock(path="/file/upload", rfile=io.BytesIO(body), wfile=io.BytesIO())
        handler.headers = {"Content-Type": "multipart/form-data; boundary=test",
                           "Content-Length": str(len(body)), "X-Access-Token": "test"}
        cls = make_handler(lambda: None, "test", "test", upload_max_bytes=SCRIPT_MAX_BYTES,
                           upload_store=store_script, upload_retention_days=0, block_browser=True)
        handler.refuse_browser.side_effect = lambda: cls.refuse_browser(handler)
        cls.do_POST(handler)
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
        self.assertEqual(self.upload("script-3", "new", "实验 (2).py")[0], 200)
        self.assertEqual(Path(first["path"]).read_bytes(), b"abc")
        receipt = self.card.dispatch("check_upload", {"script_file": first["path"]})
        self.assertEqual(receipt["bytes"], 3)
        self.assertEqual(receipt["name"], "实验.py")

    def test_list_and_select_by_name(self):
        backend = Mock()
        card = ScriptCard(backend)
        self.assertEqual(card.dispatch("list", {}), {"total": 0, "scripts": []})
        _, first = self.upload("a", "abc", "A.py")
        _, second = self.upload("b", "test", "实验.py")
        path = Path(second["path"])
        path.with_name("link").symlink_to(path)
        items = card.dispatch("list", {})["scripts"]
        self.assertEqual([row["name"] for row in items], ["A.py", "实验.py"])
        self.assertEqual(items[1], {"name": "实验.py", "bytes": 4, "date": path.parent.parent.name,
                                    "upload_id": path.parent.relative_to(self.root).as_posix()})
        for name in ("", " ", None, "不存在", "../A.py", "/A.py"):
            with self.assertRaises(ValueError):
                card.dispatch("run_script", {"name": name, "script_file": first["path"]})
        backend.run_script.assert_not_called()
        card.dispatch("run_script", {"name": " 实验.PY ", "script_file": first["path"]})
        backend.run_script.assert_called_once_with(path)
        old = self.root / "2001-01-01" / "script-old" / "A.py"
        old.parent.mkdir(parents=True)
        old.write_bytes(b"old")
        with self.assertRaisesRegex(ValueError, "同名"):
            card.dispatch("run_script", {"name": "A.py"})

    def test_rename_preserves_content_and_rejects_stale_or_conflicting_names(self):
        _, saved = self.upload("a", "original", "old.py")
        item = self.card.dispatch("list", {})["scripts"][0]
        old = Path(saved["path"])
        _, other = self.upload("b", "other", "Other.py")
        for name in ("", None, "../x", "a/b", "a.", "OTHER.py", "测" * 70):
            with self.assertRaises(ValueError):
                self.card.dispatch("rename", {**item, "new_name": name})
        self.assertEqual(Path(other["path"]).read_bytes(), b"other")
        renamed = self.card.dispatch("rename", {**item, "new_name": "新脚本.py"})
        self.assertEqual(renamed, {"name": "新脚本.py", "upload_id": item["upload_id"]})
        self.assertFalse(old.exists())
        self.assertEqual(old.with_name("新脚本.py").read_bytes(), b"original")
        with self.assertRaises(ValueError):
            self.card.dispatch("rename", {**item, "new_name": "stale.py"})
        self.assertEqual(self.card.dispatch("delete", {**renamed, "confirm": True})["deleted"], "新脚本.py")

    def test_delete_requires_confirmation_and_original_upload(self):
        _, saved = self.upload("a", "test")
        item = self.card.dispatch("list", {})["scripts"][0]
        args = {"name": item["name"], "upload_id": item["upload_id"]}
        path = Path(saved["path"])
        for changes in ({}, {"confirm": False}, {"confirm": "true"}, {"confirm": 1},
                        {"confirm": True, "name": "../实验.py"}, {"confirm": True, "upload_id": "bad"}):
            with self.assertRaises(ValueError):
                self.card.dispatch("delete", {**args, **changes})
            self.assertEqual(path.read_bytes(), b"test")
        args["confirm"] = True
        self.assertEqual(self.card.dispatch("delete", args)["deleted"], item["name"])
        self.assertFalse(path.exists())
        self.assertEqual(self.card.dispatch("list", {})["scripts"], [])
        _, new = self.upload("b", "new")
        with self.assertRaises(ValueError):
            self.card.dispatch("delete", args)
        self.assertEqual(Path(new["path"]).read_bytes(), b"new")

    def test_run_script(self):
        schema = self.card.get_tool()["inputSchema"]
        action = schema["properties"]["action"]
        self.assertEqual(action["default"], "check_upload")
        self.assertEqual(action["enum"], ["check_upload", "list", "run_script", "rename", "delete"])
        self.assertEqual(schema["x-completion"]["actions"], ["run_script"])
        content = "# 示例 & + %\nraise AssertionError"
        _, saved = self.upload("script-1", content)
        args = {"script_file": saved["path"]}
        client = ISWClient("http://localhost", 5)
        client.opener = Mock()
        results = Queue()
        backend = ISWDevice(client, acp_callback=lambda *args: results.put(args))
        card = ScriptCard(backend)
        with self.assertRaises(ValueError):
            card.dispatch("simulate_execution", args)
        with self.assertRaisesRegex(ValueError, "只读"):
            card.dispatch("run_script", args)
        self.assertEqual(card.dispatch("check_upload", args)["path"], saved["path"])
        client.opener.open.assert_not_called()
        with self.assertRaisesRegex(ValueError, "只读部署"):
            backend.reconfigure(mode="live")
        client.opener.open.assert_not_called()
        # Separate mock deployment for the pre-existing writable-mode tests.
        backend = ISWDevice(client, readonly=False, acp_callback=lambda *args: results.put(args))
        card = ScriptCard(backend)
        client.opener.open.return_value = io.BytesIO(b'{"Status":300}')
        with self.assertRaisesRegex(ValueError, "空闲"):
            card.dispatch("run_script", args)
        for reply, expected in [(b'{"IsSuccess":true,"id":0,"Message":""}', "completed"),
                                (b'{"IsSuccess":false,"Message":"failed"}', "error"),
                                (b'{"code":3,"message":"failed"}', "error")]:
            client.opener.open.reset_mock()
            client.opener.open.side_effect = [io.BytesIO(b'{"Status":200}'), io.BytesIO(reply)]
            started = card.dispatch("run_script", args)
            card.response_sent(started["action_id"])
            aid, status, result, name = results.get(timeout=3)
            self.assertEqual((aid, status, name), (started["action_id"], expected, card.name))
            self.assertEqual(client.opener.open.call_count, 2)
            req = client.opener.open.call_args.args[0]
            self.assertEqual(req.get_method(), "POST")
            url = urlsplit(req.full_url)
            self.assertEqual(url.path, "/v1/LhsInstrument/RunScriptByContent")
            self.assertEqual(parse_qs(url.query, keep_blank_values=True), {
                "id": ["0"], "language": [""], "scriptName": ["实验.py"], "scriptContent": [content]})

    def test_run_requires_valid_upload_and_running_card(self):
        _, saved = self.upload("script-1", "abc")
        args = {"script_file": saved["path"]}
        self.card.stop()
        with self.assertRaisesRegex(ValueError, "停止"):
            self.card.dispatch("run_script", args)
        self.card.start()
        Path(saved["path"]).unlink()
        for invalid in ({}, args, {"script_file": __file__}):
            with self.assertRaises(ValueError):
                self.card.dispatch("run_script", invalid)

    def test_old_upload_survives_and_blocks_case_variants(self):
        old = self.root / "2001-01-01" / "script-legacy" / "Test.py"
        old.parent.mkdir(parents=True)
        old.write_bytes(b"original")
        self.assertEqual(self.upload("script-a", "new")[0], 200)
        self.assertEqual(self.upload("script-b", "new", "TEST.PY")[0], 409)
        self.assertEqual(old.read_bytes(), b"original")

    def test_concurrent_uploads(self):
        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(lambda i: self.upload(f"script-{i}", str(i)), range(4)))
        self.assertEqual(sorted(code for code, _ in results), [200, 409, 409, 409])
        self.assertEqual(len(list(self.root.rglob("实验.py"))), 1)

    def test_script_size_limit(self):
        prop = self.card.get_tool()["inputSchema"]["properties"]["script_file"]
        self.assertEqual(prop["maxBytes"], SCRIPT_MAX_BYTES)
        self.assertEqual(self.upload("a", "x" * (SCRIPT_MAX_BYTES + 1))[0], 413)
        status, saved = self.upload("a", "x" * SCRIPT_MAX_BYTES)
        self.assertEqual(status, 200)
        Path(saved["path"]).write_bytes(b"x" * (SCRIPT_MAX_BYTES + 1))
        self.assertEqual(self.card.dispatch("list", {})["total"], 1)
        with self.assertRaisesRegex(ValueError, "超过"):
            self.card.dispatch("check_upload", {"script_file": saved["path"]})

    def test_default_upload_store_and_disabled_upload(self):
        handler = Mock(path="/file/upload", headers={})
        handler.refuse_browser.return_value = False
        with patch.object(file_intake, "serve_upload", return_value=True) as serve:
            make_handler(lambda: None, "test", "test").do_POST(handler)
            serve.assert_not_called()
            handler.send_json.assert_called_once_with(404, {"error": "not found"})
            make_handler(lambda: None, "test", "test", upload_max_bytes=123).do_POST(handler)
            serve.assert_called_once_with(handler, max_bytes=123, retention_days=None,
                                          store=None)

    def test_default_store_is_resolved_per_request(self):
        handler = Mock(path="/file/upload", rfile=io.BytesIO(b"x"), wfile=io.BytesIO())
        handler.headers = {"Content-Length": "1", "X-Access-Token": "test"}
        parsed = ("a.txt", io.BytesIO(b"x"), {})
        with patch.object(file_intake, "parse_multipart", return_value=parsed), \
             patch.object(file_intake, "store_stream", return_value={"ok": True}) as store:
            self.assertTrue(file_intake.serve_upload(handler))
            store.assert_called_once()
            file_intake.handle_upload({}, b"x", str(self.root), token="test", provided_token="test")
            self.assertEqual(store.call_count, 2)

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
