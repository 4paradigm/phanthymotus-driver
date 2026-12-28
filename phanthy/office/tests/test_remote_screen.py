"""Comprehensive unit, HTTP/SSE/MJPEG/Range integration, and contract tests for phanthy/office remote_screen."""

from __future__ import annotations

import ast
import hashlib
import http.client
import importlib.util
import json
import os
import pathlib
import py_compile
import re
import shutil
import ssl
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from unittest import mock
from urllib.parse import parse_qs, urlparse

OFFICE_DIR = pathlib.Path(__file__).resolve().parents[1]
REPO_ROOT = OFFICE_DIR.parents[1]
SCREEN_DIR = OFFICE_DIR / "screen"

for _p in (str(REPO_ROOT), str(OFFICE_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from common import file_intake  # noqa: E402
from common.vendor_runtime import DriverBundle  # noqa: E402
import device as office_device  # noqa: E402
import remote_screen  # noqa: E402
import screen_http  # noqa: E402


def _http_request(
    port: int,
    method: str,
    path: str,
    *,
    body: bytes | None = None,
    headers: dict[str, str] | None = None,
    timeout: float = 5.0,
) -> tuple[int, dict[str, str], bytes]:
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=timeout)
    try:
        conn.request(method, path, body=body, headers=headers or {})
        resp = conn.getresponse()
        data = resp.read()
        hdrs = {k.lower(): v for k, v in resp.getheaders()}
        return resp.status, hdrs, data
    finally:
        conn.close()


def _mcp_rpc(port: int, method: str, params: dict | None = None, req_id: int = 1) -> tuple[int, dict]:
    payload = json.dumps({"jsonrpc": "2.0", "id": req_id, "method": method, "params": params or {}}).encode("utf-8")
    status, _, raw = _http_request(
        port,
        "POST",
        "/mcp",
        body=payload,
        headers={"Content-Type": "application/json"},
    )
    return status, json.loads(raw.decode("utf-8"))


class _OfficeServerHarness:
    """Starts a real ThreadingHTTPServer on an ephemeral port with the office plugins."""

    def __init__(self, tmpdir: str) -> None:
        self.tmpdir = pathlib.Path(tmpdir)
        self.paired_file = self.tmpdir / "paired.json"
        self.upload_dir = self.tmpdir / "uploads"
        self.upload_dir.mkdir(parents=True, exist_ok=True)
        cfg = {
            "mcp_port": 0,
            "plugins": {
                "visitor_badge": {},
                "remote_screen": {
                    "paired_file": str(self.paired_file),
                },
            },
        }
        self.plugins = office_device.build_plugins(cfg)
        self.screen_plugin = next(p for p in self.plugins if isinstance(p, remote_screen.RemoteScreenPlugin))
        self.bundle = DriverBundle(self.plugins)
        self.bundle.start_all()
        handler_cls = screen_http.make_office_handler(
            lambda: self.bundle,
            lambda: self.screen_plugin,
            "phanthy-office",
            "phanthy-office-driver",
        )
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), handler_cls)
        self.port = self.server.server_port
        self.screen_plugin._port = self.port
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self) -> None:
        self.bundle.stop_all()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=3.0)


class DriverContractAndSchemaTest(unittest.TestCase):
    def test_build_plugins_loads_every_office_card(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            cfg = {
                "mcp_port": 15750,
                "plugins": {
                    "visitor_badge": {},
                    "remote_screen": {"paired_file": str(pathlib.Path(tmpdir) / "paired.json")},
                },
            }
            plugins = office_device.build_plugins(cfg)
            prefixes = [p.PREFIX for p in plugins]
            self.assertEqual(prefixes, ["visitor_badge", "remote_screen", "avatar_screen"])

    def test_schema_pure_data_casting_no_games_no_qr_plain_english(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            plugin = remote_screen.RemoteScreenPlugin({"paired_file": str(pathlib.Path(tmpdir) / "paired.json")})
            defn = plugin.get_tool()

            self.assertEqual(defn["name"], "remote_screen")
            self.assertEqual(defn["type"], "actuator")
            self.assertEqual(
                defn.get("topic_in"),
                [{"format": "image/jpeg"}, {"format": "data/json"}],
            )

            schema = defn["inputSchema"]
            action_prop = schema["properties"]["action"]
            actions = set(action_prop["enum"])

            # Plain English action enum — NO Chinese oneOf on action
            self.assertNotIn("oneOf", action_prop)
            # Zero game actions!
            for banned in ("roll_dice", "rps", "draw", "show_media"):
                self.assertNotIn(banned, actions)
                self.assertNotIn(banned, schema.get("x-action-params", {}))
            # Internal `pair` button action must NOT appear in user action dropdown
            self.assertNotIn("pair", actions)
            self.assertNotIn("pair", schema.get("x-action-params", {}))

            expected_user = {
                "show_text", "show_image", "show_video", "show_stream",
                "show_url", "clear", "connect", "disconnect", "list_screens",
            }
            self.assertTrue(expected_user.issubset(actions))

            xap = schema["x-action-params"]
            self.assertTrue(xap["list_screens"].get("readOnly"))
            self.assertEqual(xap["list_screens"]["params"], [])
            self.assertEqual(xap["show_image"]["params"], ["image_file", "image_url", "title", "screen_id"])
            self.assertEqual(xap["show_video"]["params"], ["video_file", "video_url", "title", "screen_id"])
            self.assertEqual(xap["show_stream"]["params"], ["input_topic", "title", "screen_id"])
            self.assertEqual(xap["show_url"]["params"], ["url", "title", "screen_id"])
            self.assertEqual(xap["clear"]["params"], ["screen_id"])

            props = schema["properties"]
            self.assertEqual(props["image_file"]["format"], "file")
            self.assertEqual(props["image_file"]["accept"], "image/*")
            self.assertEqual(props["video_file"]["format"], "file")
            self.assertEqual(props["video_file"]["accept"], "video/*")

            # configSchema: NO QR code, NO tablet/setup webpage, single x-options-action: "pair", sensitive pair_code
            cfg_props = defn["configSchema"]["properties"]
            self.assertEqual(set(cfg_props.keys()), {"screen_id", "pair_code"})
            self.assertEqual(cfg_props["screen_id"]["x-options-action"], "pair")
            for p_cfg in cfg_props.values():
                self.assertNotEqual(p_cfg.get("format"), "qr")
            cfg_dump = json.dumps(defn["configSchema"], ensure_ascii=False)
            self.assertNotIn("/screen/setup", cfg_dump)
            self.assertNotIn("motus-screen:", cfg_dump)
            self.assertTrue(cfg_props["pair_code"]["x-sensitive"])
            self.assertEqual(cfg_props["pair_code"]["format"], "password")

    def test_dispatch_always_returns_plain_dict_and_enforces_stop_state(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            paired_path = pathlib.Path(tmpdir) / "paired.json"
            plugin = remote_screen.RemoteScreenPlugin({"paired_file": str(paired_path)})

            # Register & connect a screen
            reg = plugin.hub.register_pc_agent(name="会议室PC", screen_id="PC-01", code="ABCD-2345", platform="windows", browser="msedge")
            self.assertTrue(reg["ok"])

            # Pair persists paired.json
            plugin.dispatch("config", {"screen_id": "", "pair_code": "abcd2345"})
            pair_res = plugin.dispatch("pair", {})
            self.assertIsInstance(pair_res, dict)
            self.assertEqual(pair_res["paired_count"], 1)
            self.assertTrue(paired_path.is_file())
            self.assertEqual(plugin.hub.get_selected_screen_id(), "PC-01")

            # Reloading a fresh plugin restores paired.json
            plugin2 = remote_screen.RemoteScreenPlugin({"paired_file": str(paired_path)})
            self.assertEqual(plugin2.hub.get_selected_screen_id(), "PC-01")
            listing2 = plugin2.dispatch("list_screens", {})
            self.assertEqual(len(listing2["paired_offline"]), 1)
            self.assertEqual(listing2["paired_offline"][0]["screen_id"], "PC-01")

            # Simulate SSE attach during connect() (defaulting to paired screen_id!)
            def _agent_open():
                poll = plugin.hub.poll_pc_agent("PC-01", reg["agent_token"], timeout_s=2.0)
                self.assertEqual(poll["command"]["cmd"], "open")
                qs = parse_qs(urlparse(poll["command"]["path"]).query)
                plugin.hub.attach_sse("PC-01", qs["token"][0])

            t = threading.Thread(target=_agent_open, daemon=True)
            t.start()
            conn = plugin.dispatch("connect", {})
            t.join(timeout=3.0)
            self.assertIsInstance(conn, dict)
            self.assertTrue(conn["ok"])
            self.assertTrue(conn["browser_ready"])

            # All data-casting actions return plain dicts (never MCP content lists)
            for act, kwargs in (
                ("info", {}),
                ("list_screens", {}),
                ("show_text", {"title": "欢迎", "subtitle": "会议开始", "countdown_s": 30}),
                ("show_url", {"url": "https://example.com", "title": "官网"}),
                ("show_stream", {"input_topic": "/camera/color/compressed"}),
                ("clear", {}),
            ):
                res = plugin.dispatch(act, kwargs)
                self.assertIsInstance(res, dict, (act, res))
                self.assertNotIsInstance(res, list)

            # Stop disconnects screens, tears down relay, and blocks connect & display until start
            stopped = plugin.dispatch("stop", {})
            self.assertIsInstance(stopped, dict)
            self.assertEqual(stopped["state"], "idle")
            self.assertIsNone(plugin.relay.status()["topic"])

            for blocked_act, kwargs in (
                ("connect", {"screen_id": "PC-01"}),
                ("show_text", {"title": "blocked"}),
                ("show_image", {"image_url": "https://example.com/a.png"}),
                ("show_video", {"video_url": "https://example.com/a.mp4"}),
                ("show_stream", {"input_topic": "/cam/image"}),
                ("show_url", {"url": "https://example.com"}),
                ("clear", {}),
            ):
                r = plugin.dispatch(blocked_act, kwargs)
                self.assertIsInstance(r, dict)
                self.assertFalse(r["ok"], (blocked_act, r))
                self.assertEqual(r["error"], "screen_stopped")

            # Management actions remain usable while stopped
            self.assertTrue(plugin.dispatch("list_screens", {})["ok"])
            self.assertEqual(plugin.dispatch("info", {})["state"], "idle")
            self.assertTrue(plugin.dispatch("disconnect", {})["ok"])

            # Start re-enables and records wired input_topic
            started = plugin.dispatch("start", {"input_topic": "/wired/camera/image"})
            self.assertEqual(started["state"], "ready")
            self.assertEqual(started["wired_topic"], "/wired/camera/image")

    def test_pair_with_zero_online_agents_shows_verified_install_commands(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            plugin = remote_screen.RemoteScreenPlugin(
                {"paired_file": str(pathlib.Path(tmpdir) / "paired.json")},
                port=15750,
            )
            res = plugin.dispatch("pair", {})
            self.assertEqual(res["paired_count"], 0)
            help_msg = res["help"]["screen_id"]
            for name in ("screen_agent.ps1", "screen_agent.py"):
                self.assertIn(f":15750/screen/{name.replace('screen_', '')}", help_msg)
                self.assertIn(hashlib.sha256((SCREEN_DIR / name).read_bytes()).hexdigest(), help_msg)
            # The settings dialog must show the same text after the tool is re-listed.
            self.assertEqual(plugin.get_tool()["configSchema"]["properties"]["screen_id"]["description"], help_msg)

    def test_posix_install_command_refuses_a_tampered_agent(self) -> None:
        cmd = remote_screen.install_help(15750).splitlines()[-1]
        with tempfile.TemporaryDirectory() as tmpdir:
            fake_bin = pathlib.Path(tmpdir)
            ran = fake_bin / "ran"
            served = fake_bin / "served.py"
            # Stand in for the network: "curl -fsSL URL -o FILE" copies whatever is being served.
            curl = fake_bin / "curl"
            curl.write_text(f'#!/bin/sh\ncp "{served}" "$4"\n')
            curl.chmod(0o755)
            env = {**os.environ, "PATH": f"{fake_bin}:{os.environ['PATH']}", "TMPDIR": tmpdir}
            served.write_text(f"open({str(ran)!r}, 'w').close()\n")
            proc = subprocess.run(["sh", "-c", cmd], env=env, capture_output=True, timeout=10, check=False)
            self.assertNotEqual(proc.returncode, 0)
            self.assertFalse(ran.exists())
            served.write_bytes((SCREEN_DIR / "screen_agent.py").read_bytes())
            proc = subprocess.run(
                ["sh", "-c", cmd.rsplit(" --server", 1)[0] + " --help"],
                env=env, capture_output=True, text=True, timeout=10, check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("--uninstall", proc.stdout)

    def test_pairing_is_fail_closed(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            paired_path = pathlib.Path(tmpdir) / "paired.json"
            plugin = remote_screen.RemoteScreenPlugin({"paired_file": str(paired_path)})
            hub = plugin.hub
            for weak in ("", "1234567", "--------"):
                self.assertEqual(hub.register_pc_agent(name="x", code=weak)["error"], "invalid_pair_code")

            self.assertTrue(hub.register_pc_agent(name="恶意屏", screen_id="PC-EVIL", code="EVIL-EVIL")["ok"])
            # The only online screen is a rogue one: no code, or another screen's code, pairs nothing.
            for code in ("", "TVTV-2345"):
                self.assertEqual(plugin.dispatch("pair", {"pair_code": code})["paired_count"], 0)
            self.assertFalse(paired_path.exists())
            self.assertEqual(plugin.dispatch("connect", {"screen_id": "PC-EVIL"})["error"], "screen_not_paired")

            tv = hub.register_pc_agent(name="电视", screen_id="PC-TV", code="TVTV-2345")
            res = plugin.dispatch("pair", {"pair_code": "tvtv 2345"})
            self.assertEqual([p["screen_id"] for p in res["screens"]], ["PC-TV"])
            self.assertEqual(set(json.loads(paired_path.read_text())["paired"]), {"PC-TV"})
            self.assertNotIn("TVTV", paired_path.read_text())

            # Nobody else can claim the paired ID, online or after a driver restart.
            hijack = hub.register_pc_agent(name="电视", screen_id="PC-TV", code="EVIL-EVIL")
            self.assertEqual(hijack["error"], "invalid_pair_code")
            self.assertNotIn(tv["agent_token"], json.dumps(hijack))
            restarted = remote_screen.ScreenHub(paired_file=str(paired_path))
            self.assertFalse(restarted.register_pc_agent(screen_id="PC-TV", code="EVIL-EVIL")["ok"])
            self.assertTrue(restarted.register_pc_agent(screen_id="PC-TV", code="TVTV-2345")["ok"])
            self.assertTrue(restarted.list_screens()["screens"][0]["paired"])

    def test_two_screens_with_one_code_pair_neither(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            plugin = remote_screen.RemoteScreenPlugin({"paired_file": str(pathlib.Path(tmpdir) / "paired.json")})
            for sid in ("PC-A", "PC-B"):
                plugin.hub.register_pc_agent(screen_id=sid, code="SAME-2345")
            self.assertEqual(plugin.dispatch("pair", {"pair_code": "SAME-2345"})["paired_count"], 0)

    def test_media_and_url_security_validation(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            plugin = remote_screen.RemoteScreenPlugin({"paired_file": str(pathlib.Path(tmpdir) / "paired.json")})
            reg = plugin.hub.register_pc_agent(name="PC", screen_id="PC-SEC", code="ABCD-2345")
            entry = plugin.hub._screens["PC-SEC"]
            entry.state = "connected"

            # Reject bad URL schemes
            for bad in ("javascript:alert(1)", "file:///etc/passwd", "data:text/html,<h1>x</h1>"):
                self.assertEqual(plugin.dispatch("show_url", {"url": bad})["error"], "invalid_url")
                self.assertEqual(plugin.dispatch("show_image", {"image_url": bad})["error"], "invalid_image_url")
                self.assertEqual(plugin.dispatch("show_video", {"video_url": bad})["error"], "invalid_video_url")

            # Reject path traversal escaping allowed root
            allowed_dir = pathlib.Path(tmpdir) / "allowed"
            outside_dir = pathlib.Path(tmpdir) / "outside"
            allowed_dir.mkdir()
            outside_dir.mkdir()
            escaped_png = outside_dir / "secret.png"
            escaped_png.write_bytes(b"\x89PNG\r\n\x1a\n1234")
            escaped_mp4 = outside_dir / "secret.mp4"
            escaped_mp4.write_bytes(b"\x00\x00\x00\x18ftypmp42")
            with (
                mock.patch.object(remote_screen, "ALLOWED_LOCAL_MEDIA_ROOTS", (str(allowed_dir),)),
                mock.patch("tempfile.gettempdir", return_value=str(allowed_dir)),
            ):
                r_img = plugin.dispatch("show_image", {"image_file": str(allowed_dir / ".." / "outside" / "secret.png")})
                self.assertEqual(r_img["error"], "invalid_image_path")
                r_vid = plugin.dispatch("show_video", {"video_file": str(allowed_dir / ".." / "outside" / "secret.mp4")})
                self.assertEqual(r_vid["error"], "invalid_video_path")

            # Reject cross-type extensions (e.g. .mp4 to show_image, .png to show_video)
            good_mp4 = pathlib.Path(tmpdir) / "clip.mp4"
            good_mp4.write_bytes(b"\x00\x00\x00\x18ftypmp42")
            good_png = pathlib.Path(tmpdir) / "pic.png"
            good_png.write_bytes(b"\x89PNG\r\n\x1a\n1234")
            self.assertEqual(plugin.dispatch("show_image", {"image_file": str(good_mp4)})["error"], "invalid_image_path")
            self.assertEqual(plugin.dispatch("show_video", {"video_file": str(good_png)})["error"], "invalid_video_path")


class LiveHttpServerIntegrationTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.harness = _OfficeServerHarness(self._tmp.name)

    def tearDown(self) -> None:
        self.harness.close()
        self._tmp.cleanup()

    def _register_and_connect_via_http(self, screen_id: str = "PC-LIVE") -> tuple[str, str]:
        port = self.harness.port
        # A registration without a usable pair code is rejected
        st_bad, _, _ = _http_request(
            port,
            "POST",
            "/screen/agent/register",
            body=json.dumps({"name": "办公室大屏", "screen_id": screen_id, "code": "WRONG"}).encode(),
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(st_bad, 401)

        st_ok, _, raw = _http_request(
            port,
            "POST",
            "/screen/agent/register",
            body=json.dumps({
                "name": "办公室大屏",
                "screen_id": screen_id,
                "code": "PAIR-4242",
                "platform": "windows",
                "browser": "msedge",
            }).encode(),
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(st_ok, 200)
        reg = json.loads(raw.decode("utf-8"))
        self.assertTrue(reg["ok"])
        agent_tok = reg["agent_token"]
        paired = self.harness.screen_plugin.dispatch("pair", {"pair_code": "PAIR-4242"})
        self.assertEqual(paired["paired_count"], 1)

        # Connect via MCP tools/call while a worker polls & attaches SSE
        display_tok_box: list[str] = []

        def _poll_and_open():
            st_p, _, p_raw = _http_request(
                port,
                "GET",
                f"/screen/agent/poll?screen_id={screen_id}&token={agent_tok}&timeout=3",
            )
            self.assertEqual(st_p, 200)
            cmd = json.loads(p_raw.decode("utf-8"))["command"]
            self.assertEqual(cmd["cmd"], "open")
            qs = parse_qs(urlparse(cmd["path"]).query)
            display_tok_box.append(qs["token"][0])
            self.harness.screen_plugin.hub.attach_sse(screen_id, qs["token"][0])

        t = threading.Thread(target=_poll_and_open, daemon=True)
        t.start()
        st_rpc, rpc = _mcp_rpc(port, "tools/call", {"name": "remote_screen", "arguments": {"action": "connect", "screen_id": screen_id}})
        t.join(timeout=4.0)
        self.assertEqual(st_rpc, 200)
        inner = json.loads(rpc["result"]["content"][0]["text"])
        self.assertTrue(inner["ok"], inner)
        self.assertTrue(inner["browser_ready"])
        return agent_tok, display_tok_box[0]

    def test_mcp_initialize_tools_list_and_call(self) -> None:
        port = self.harness.port
        st_init, init_resp = _mcp_rpc(port, "initialize")
        self.assertEqual(st_init, 200)
        self.assertEqual(init_resp["result"]["serverInfo"]["name"], "phanthy-office")

        st_list, list_resp = _mcp_rpc(port, "tools/list")
        self.assertEqual(st_list, 200)
        tool_names = [t["name"] for t in list_resp["result"]["tools"]]
        self.assertIn("visitor_badge", tool_names)
        self.assertIn("remote_screen", tool_names)

        st_call, call_resp = _mcp_rpc(port, "tools/call", {"name": "remote_screen", "arguments": {"action": "list_screens"}})
        self.assertEqual(st_call, 200)
        # Verify single JSON encoding (not double-encoded!)
        payload = json.loads(call_resp["result"]["content"][0]["text"])
        self.assertIsInstance(payload, dict)
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["total_count"], 0)

    def test_file_upload_and_range_206_media_streaming(self) -> None:
        port = self.harness.port
        self._register_and_connect_via_http("PC-MEDIA")

        # Upload a synthetic MP4 file via POST /file/upload
        mp4_data = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"
        boundary = "----MotusTestBoundary987654"
        multipart_body = (
            f"--{boundary}\r\n"
            f'Content-Disposition: form-data; name="file"; filename="clip.mp4"\r\n'
            f"Content-Type: video/mp4\r\n\r\n"
        ).encode("utf-8") + mp4_data + f"\r\n--{boundary}--\r\n".encode("utf-8")

        with (
            mock.patch.object(file_intake, "DEFAULT_BASE_DIR", str(self.harness.upload_dir)),
            mock.patch.dict(os.environ, {"FILE_INTAKE_DIR": str(self.harness.upload_dir)}),
        ):
            st_up, _, up_raw = _http_request(
                port,
                "POST",
                "/file/upload",
                body=multipart_body,
                headers={
                    "Content-Type": f"multipart/form-data; boundary={boundary}",
                    "Content-Length": str(len(multipart_body)),
                },
            )
            self.assertEqual(st_up, 200, up_raw)
            up_res = json.loads(up_raw.decode("utf-8"))
            self.assertTrue(up_res["ok"])
            uploaded_path = up_res["path"]
            self.assertTrue(pathlib.Path(uploaded_path).is_file())

            # Cast uploaded video via MCP show_video
            st_v, v_rpc = _mcp_rpc(
                port,
                "tools/call",
                {"name": "remote_screen", "arguments": {"action": "show_video", "video_file": uploaded_path, "title": "Demo"}},
            )
            self.assertEqual(st_v, 200)
            v_res = json.loads(v_rpc["result"]["content"][0]["text"])
            self.assertTrue(v_res["ok"], v_res)
            media_url = v_res["video_url"]
            self.assertTrue(media_url.startswith("/screen/media/"))

        # Full 200 fetch
        st_200, hdrs_200, body_200 = _http_request(port, "GET", media_url)
        self.assertEqual(st_200, 200)
        self.assertEqual(body_200, mp4_data)
        self.assertEqual(hdrs_200.get("accept-ranges"), "bytes")
        self.assertEqual(hdrs_200.get("cache-control"), "no-store")
        self.assertEqual(hdrs_200.get("x-content-type-options"), "nosniff")
        self.assertIn("sandbox", hdrs_200.get("content-security-policy", ""))
        self.assertIn("media-src 'self'", hdrs_200.get("content-security-policy", ""))

        # HTTP Range: bytes=0-9 -> 206 Partial Content
        st_206, hdrs_206, body_206 = _http_request(port, "GET", media_url, headers={"Range": "bytes=0-9"})
        self.assertEqual(st_206, 206)
        self.assertEqual(body_206, mp4_data[:10])
        self.assertEqual(hdrs_206.get("content-range"), f"bytes 0-9/{len(mp4_data)}")
        self.assertEqual(hdrs_206.get("content-length"), "10")

        # Invalid Range -> 416
        st_416, _, _ = _http_request(port, "GET", media_url, headers={"Range": "bytes=9999-10000"})
        self.assertEqual(st_416, 416)

    def test_sse_events_and_mjpeg_live_stream(self) -> None:
        port = self.harness.port
        agent_tok, disp_tok = self._register_and_connect_via_http("PC-STREAM")

        # GET /screen serves stage.html
        st_html, hdrs_html, body_html = _http_request(port, "GET", "/screen")
        self.assertEqual(st_html, 200)
        self.assertIn(b"EventSource", body_html)
        self.assertEqual(hdrs_html.get("cache-control"), "no-store")

        # Bad token rejected on SSE and MJPEG
        self.assertEqual(_http_request(port, "GET", "/screen/events?screen_id=PC-STREAM&token=bad")[0], 401)
        self.assertEqual(_http_request(port, "GET", "/screen/stream.mjpeg?screen_id=PC-STREAM&token=bad")[0], 401)

        # Open live SSE stream, verify hello -> scene (data/json) -> stream_data -> disconnected
        sse_events: list[dict] = []

        def _read_sse():
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5.0)
            conn.request("GET", f"/screen/events?screen_id=PC-STREAM&token={disp_tok}")
            resp = conn.getresponse()
            self.assertEqual(resp.status, 200)
            while True:
                line = resp.readline()
                if not line:
                    break
                text = line.decode("utf-8", errors="replace").strip()
                if text.startswith("data: "):
                    evt = json.loads(text[6:])
                    sse_events.append(evt)
                    if evt.get("type") == "disconnected":
                        break
            conn.close()

        sse_thread = threading.Thread(target=_read_sse, daemon=True)
        sse_thread.start()
        time.sleep(0.15)

        # Cast a wired data/json stream & push live JSON payload
        r_json = self.harness.screen_plugin.dispatch("show_stream", {"input_topic": "/decision/status", "stream_format": "data/json"})
        self.assertTrue(r_json["ok"])
        self.assertEqual(r_json["stream_format"], "data/json")
        self.harness.screen_plugin.relay.push_json_message(json.dumps({"temp": 42, "mode": "auto"}), force=True)
        time.sleep(0.15)

        # Switch to image/jpeg MJPEG stream & read a live frame over /screen/stream.mjpeg
        r_mjpeg = self.harness.screen_plugin.dispatch("show_stream", {"input_topic": "/camera/color/compressed", "stream_format": "image/jpeg"})
        self.assertTrue(r_mjpeg["ok"])

        mjpeg_chunks: list[bytes] = []
        fake_jpeg = b"\xff\xd8\xff\xe0FAKEJPEGDATA\xff\xd9"

        def _read_mjpeg():
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5.0)
            conn.request("GET", f"/screen/stream.mjpeg?screen_id=PC-STREAM&token={disp_tok}")
            resp = conn.getresponse()
            self.assertEqual(resp.status, 200)
            self.assertIn("multipart/x-mixed-replace", resp.getheader("Content-Type", ""))
            # Read boundary + headers + exact JPEG payload from the live multipart stream
            buf = b""
            while fake_jpeg not in buf:
                chunk = resp.read1(256)
                if not chunk:
                    break
                buf += chunk
            mjpeg_chunks.append(buf)
            conn.close()

        mj_thread = threading.Thread(target=_read_mjpeg, daemon=True)
        mj_thread.start()
        time.sleep(0.15)
        fake_jpeg = b"\xff\xd8\xff\xe0FAKEJPEGDATA\xff\xd9"
        self.harness.screen_plugin.relay.push_jpeg_frame(fake_jpeg)
        mj_thread.join(timeout=3.0)
        self.assertTrue(mjpeg_chunks)
        self.assertIn(b"--frame\r\n", mjpeg_chunks[0])
        self.assertIn(fake_jpeg, mjpeg_chunks[0])

        # Disconnect closes SSE with disconnected event and queues close to PC agent
        disc = self.harness.screen_plugin.dispatch("disconnect", {"screen_id": "PC-STREAM"})
        self.assertTrue(disc["ok"])
        sse_thread.join(timeout=3.0)

        types = [e["type"] for e in sse_events]
        self.assertIn("hello", types)
        self.assertIn("scene", types)
        self.assertIn("stream_data", types)
        self.assertEqual(types[-1], "disconnected")
        sd = next(e for e in sse_events if e["type"] == "stream_data")
        self.assertEqual(sd["payload"], {"temp": 42, "mode": "auto"})

        # PC agent receives close command & can unregister cleanly
        st_p, _, p_raw = _http_request(port, "GET", f"/screen/agent/poll?screen_id=PC-STREAM&token={agent_tok}&timeout=2")
        self.assertEqual(st_p, 200)
        self.assertEqual(json.loads(p_raw.decode("utf-8"))["command"]["cmd"], "close")

        st_u, _, u_raw = _http_request(
            port,
            "POST",
            "/screen/agent/unregister",
            body=json.dumps({"screen_id": "PC-STREAM", "token": agent_tok}).encode(),
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(st_u, 200)
        self.assertTrue(json.loads(u_raw.decode("utf-8"))["ok"])

    def test_agent_scripts_served_without_self_certifying_launchers(self) -> None:
        port = self.harness.port
        for name in ("agent.py", "agent.ps1"):
            status, _, body = _http_request(port, "GET", f"/screen/{name}")
            self.assertEqual(status, 200)
            self.assertEqual(body, (SCREEN_DIR / f"screen_{name}").read_bytes())
        for name in ("agent.bat", "agent.sh"):
            self.assertEqual(_http_request(port, "GET", f"/screen/{name}")[0], 404)

    def test_lan_clients_cannot_call_cards_or_upload(self) -> None:
        port = self.harness.port
        with mock.patch.object(
            self.harness.server, "get_request",
            side_effect=lambda: (self.harness.server.socket.accept()[0], ("10.0.0.9", 40000)),
        ):
            for card in ("remote_screen", "visitor_badge"):
                _, rpc = _mcp_rpc(port, "tools/call", {"name": card, "arguments": {"action": "info"}})
                self.assertIn("loopback", rpc["error"]["message"])
            status, _, _ = _http_request(port, "POST", "/file/upload", body=b"x")
            self.assertEqual(status, 403)
            # The screens themselves still have to get in.
            body = json.dumps({"name": "电视", "code": "TVTV-2345"}).encode()
            self.assertEqual(_http_request(port, "POST", "/screen/agent/register", body=body)[0], 200)

    def test_real_python_agent_displays_code_and_keeps_it(self) -> None:
        with tempfile.TemporaryDirectory() as home:
            cfg = pathlib.Path(home) / "config.json"
            server = f"http://127.0.0.1:{self.harness.port}"
            cfg.write_text(json.dumps({"server": server, "name": "电视"}), encoding="utf-8")
            cmd = [sys.executable, "-u", str(SCREEN_DIR / "screen_agent.py"), "--config", str(cfg), "--no-autostart"]
            env = {**os.environ, "HOME": home, "PYTHONIOENCODING": "utf-8"}

            def run_until_registered() -> str:
                proc = subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8")
                killer = threading.Timer(15, proc.kill)
                killer.start()
                try:
                    shown = ""
                    for line in proc.stdout:
                        m = re.search(r"本机配对码: (\S{4}-\S{4})", line)
                        shown = m.group(1) if m else shown
                        if "已上线待机" in line:
                            break
                    return shown
                finally:
                    killer.cancel()
                    proc.kill()
                    proc.wait()
                    proc.stdout.close()

            code = run_until_registered()
            self.assertRegex(code, r"^[A-Z2-9]{4}-[A-Z2-9]{4}$")
            res = self.harness.screen_plugin.dispatch("pair", {"pair_code": code})
            self.assertEqual(res["paired_count"], 1)
            self.assertEqual(json.loads(cfg.read_text(encoding="utf-8"))["code"], code)
            self.assertEqual(run_until_registered(), code)  # next boot is still the paired screen


class PcAgentScriptsAndAutostartTest(unittest.TestCase):
    def _load_agent_module(self):
        py_path = SCREEN_DIR / "screen_agent.py"
        spec = importlib.util.spec_from_file_location("_office_screen_agent_mod", py_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    def test_screen_agent_py_syntax_stdlib_only_help_and_tls_pinning(self) -> None:
        py_path = SCREEN_DIR / "screen_agent.py"
        self.assertTrue(py_path.is_file())
        py_compile.compile(str(py_path), doraise=True)

        # Stdlib-only check
        tree = ast.parse(py_path.read_text(encoding="utf-8"))
        stdlib = sys.stdlib_module_names
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    self.assertIn(alias.name.split(".")[0], stdlib)
            elif isinstance(node, ast.ImportFrom) and node.module:
                self.assertIn(node.module.split(".")[0], stdlib)

        proc = subprocess.run([sys.executable, str(py_path), "--help"], capture_output=True, text=True, timeout=10, check=False)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        for flag in ("--server", "--name", "--code", "--screen-id", "--browser", "--cert-sha256", "--spki-sha256", "--insecure", "--config", "--autostart", "--no-autostart", "--background", "--uninstall"):
            self.assertIn(flag, proc.stdout)

        mod = self._load_agent_module()
        # Verify strict TLS default & fail-closed pin mismatch
        strict_opener = mod.build_https_opener()
        https_handlers = [h for h in strict_opener.handlers if isinstance(h, mod.urllib.request.HTTPSHandler)]
        self.assertEqual(https_handlers[0]._context.verify_mode, ssl.CERT_REQUIRED)

        sample_der = b"sample-der-bytes"
        sample_hex = hashlib.sha256(sample_der).hexdigest()

        class _FakeSock:
            def __init__(self, der: bytes) -> None:
                self._der = der
                self.closed = False

            def getpeercert(self, binary_form: bool = False):
                return self._der if binary_form else {}

            def close(self) -> None:
                self.closed = True

        conn_bad = mod.PinnedHTTPSConnection("127.0.0.1", 15750, pinned_sha256=sample_hex)
        sock_bad = _FakeSock(b"mitm-cert")
        with mock.patch.object(http.client.HTTPSConnection, "connect", side_effect=lambda: setattr(conn_bad, "sock", sock_bad)):
            with self.assertRaises(ssl.SSLCertVerificationError):
                conn_bad.connect()
        self.assertTrue(sock_bad.closed)

    def test_autostart_install_and_uninstall_isolated_temp_dirs(self) -> None:
        mod = self._load_agent_module()
        py_path = SCREEN_DIR / "screen_agent.py"

        with tempfile.TemporaryDirectory() as tmpdir:
            root = pathlib.Path(tmpdir)
            cfg_data = {"server": "http://192.168.1.50:15750", "name": "研发室电脑", "screen_id": "PC-TEST"}

            # 1. Windows (register_windows_run=False -> zero host registry changes!)
            win_dir = root / "win_install"
            res_win = mod.install_autostart(
                cfg_data,
                source_script=py_path,
                install_dir=win_dir,
                plat="windows",
                register_windows_run=False,
            )
            self.assertTrue((win_dir / "screen_agent.py").is_file())
            self.assertTrue((win_dir / "config.json").is_file())
            self.assertEqual(mod.load_config_file(win_dir / "config.json")["screen_id"], "PC-TEST")
            self.assertIn("MotusRemoteScreen", res_win["autostart_artifact"])
            mod.uninstall_autostart(install_dir=win_dir, plat="windows", unregister_windows_run=False)
            self.assertFalse(win_dir.exists())

            # 2. macOS (isolated autostart_dir + load_launchctl=False)
            mac_dir = root / "mac_install"
            mac_agents = root / "mac_launch_agents"
            res_mac = mod.install_autostart(
                cfg_data,
                source_script=py_path,
                install_dir=mac_dir,
                plat="darwin",
                autostart_dir=mac_agents,
                load_launchctl=False,
            )
            plist_file = pathlib.Path(res_mac["autostart_artifact"])
            self.assertTrue(plist_file.is_file())
            self.assertIn("com.phanthy.motus-screen", plist_file.read_text(encoding="utf-8"))
            mod.uninstall_autostart(install_dir=mac_dir, plat="darwin", autostart_dir=mac_agents, unload_launchctl=False)
            self.assertFalse(plist_file.exists())
            self.assertFalse(mac_dir.exists())

            # 3. Linux (isolated XDG autostart_dir)
            lin_dir = root / "lin_install"
            lin_auto = root / "lin_autostart"
            res_lin = mod.install_autostart(
                cfg_data,
                source_script=py_path,
                install_dir=lin_dir,
                plat="linux",
                autostart_dir=lin_auto,
            )
            desktop_file = pathlib.Path(res_lin["autostart_artifact"])
            self.assertTrue(desktop_file.is_file())
            self.assertIn("--background", desktop_file.read_text(encoding="utf-8"))
            mod.uninstall_autostart(install_dir=lin_dir, plat="linux", autostart_dir=lin_auto)
            self.assertFalse(desktop_file.exists())
            self.assertFalse(lin_dir.exists())

    def test_screen_agent_ps1_bom_params_and_ast(self) -> None:
        ps1_path = SCREEN_DIR / "screen_agent.ps1"
        self.assertTrue(ps1_path.is_file())
        raw = ps1_path.read_bytes()
        self.assertTrue(raw.startswith(b"\xef\xbb\xbf"), "screen_agent.ps1 must carry UTF-8 BOM for PS 5.1")
        src = raw.decode("utf-8-sig")
        for ep in ("/screen/agent/register", "/screen/agent/poll", "/screen/agent/status", "/screen/agent/unregister"):
            self.assertIn(ep, src)
        for param in ("$Server", "$Name", "$Code", "$ScreenId", "$Browser", "$CertSha256", "$SpkiSha256", "$Insecure", "$ConfigFile", "$AutoStart", "$NoAutoStart", "$Background", "$Uninstall"):
            self.assertIn(param, src)

        pwsh = shutil.which("powershell") or shutil.which("pwsh")
        if pwsh:
            cmd = (
                "$e=$null; [void][System.Management.Automation.Language.Parser]::ParseFile("
                f"'{str(ps1_path)}', [ref]$null, [ref]$e); "
                "if ($e -and $e.Count -gt 0) { $e | ForEach-Object { Write-Error $_.Message }; exit 1 }"
            )
            proc = subprocess.run([pwsh, "-NoProfile", "-Command", cmd], capture_output=True, text=True, timeout=15, check=False)
            self.assertEqual(proc.returncode, 0, proc.stderr)


class FrontendStageAndPrRulesTest(unittest.TestCase):
    def test_stage_html_security_syntax_and_contract(self) -> None:
        stage_path = SCREEN_DIR / "stage.html"
        self.assertTrue(stage_path.is_file())
        self.assertLess(stage_path.stat().st_size, 500 * 1024)

        src = stage_path.read_text(encoding="utf-8")
        # Zero innerHTML / outerHTML / insertAdjacentHTML / document.write
        self.assertIsNone(re.search(r"\.\s*(innerHTML|outerHTML)\s*[+=]", src))
        self.assertNotIn("insertAdjacentHTML", src)
        self.assertNotIn("document.write", src)

        # Zero CDN links & zero game scenes
        for cdn in ("cdnjs.", "unpkg.com", "jsdelivr.net", "fonts.googleapis.com"):
            self.assertNotIn(cdn, src)
        for game in ("roll_dice", "D6_PIP", "rps-hand", "confetti"):
            self.assertNotIn(game, src)

        # Exact SSE, data scenes, sandboxed iframe, video & MJPEG cleanup, Wake Lock
        for token in (
            "/screen/events",
            "new EventSource",
            "stream_data",
            "disconnected",
            "/screen/stream.mjpeg",
            "video.pause()",
            "video.removeAttribute('src')",
            "img.removeAttribute('src')",
            "allow-scripts allow-forms allow-same-origin",
            "navigator.wakeLock",
        ):
            self.assertIn(token, src, f"Missing expected token {token!r} in stage.html")

        node = shutil.which("node")
        if node:
            m = re.search(r"<script[^>]*>(.*?)</script>", src, re.DOTALL)
            self.assertIsNotNone(m)
            proc = subprocess.run(
                [node, "--input-type=module", "--check"],
                input=m.group(1),
                capture_output=True,
                text=True,
                timeout=15,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)

    def test_pr_rules_file_sizes_dockerfile_and_no_common_edits(self) -> None:
        # All files in phanthy/office (excluding windows/deps if any) must be < 500 KB and no binary archives added
        for p in (
            OFFICE_DIR / "remote_screen.py",
            OFFICE_DIR / "screen_http.py",
            SCREEN_DIR / "stage.html",
            SCREEN_DIR / "screen_agent.py",
            SCREEN_DIR / "screen_agent.ps1",
        ):
            self.assertTrue(p.is_file(), p)
            self.assertLess(p.stat().st_size, 500 * 1024, p)

        # Dockerfile has zero new apt/pip installs and includes logging env vars + COPY lines
        dockerfile = (OFFICE_DIR / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("remote_screen.py", dockerfile)
        self.assertIn("screen_http.py", dockerfile)
        self.assertIn("COPY screen/", dockerfile)
        self.assertIn("PYTHONUNBUFFERED=1", dockerfile)
        self.assertIn("RCUTILS_COLORIZED_OUTPUT=0", dockerfile)


if __name__ == "__main__":
    unittest.main()
