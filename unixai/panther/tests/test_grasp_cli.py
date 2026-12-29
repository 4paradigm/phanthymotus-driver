"""Offline CLI/parser tests; no hardware or live driver is contacted."""

from __future__ import annotations

import io
import json
import sys
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]

from grasp_cli import GraspCLI, MCPClient, parse_command


class ParserTest(unittest.TestCase):
    def test_status_and_simple_commands(self):
        self.assertEqual(parse_command("status"), ("status", {}, True))
        self.assertEqual(parse_command("preview"), ("preview", {}, False))
        self.assertEqual(parse_command("stop"), ("stop", {}, True))
        self.assertEqual(parse_command("check"), ("check_grasp", {}, False))
        self.assertEqual(parse_command("home"), ("home", {}, False))

    def test_target_mm_and_optional_orientation(self):
        action, args, immediate = parse_command("target 421.34 -356.7 690.43")
        self.assertEqual((action, immediate), ("set_target", False))
        self.assertEqual(args, {"x": 421.34, "y": -356.7, "z": 690.43, "unit": "mm"})
        action, args, _ = parse_command("target 0.4 -0.2 0.7 0 0 0 1")
        self.assertEqual(args["orientation_xyzw"], [0.0, 0.0, 0.0, 1.0])

    def test_width_force_lift_and_pick(self):
        self.assertEqual(parse_command("width 60")[1], {"width_mm": 60.0})
        self.assertEqual(parse_command("force gentle")[1], {"force_level": "gentle"})
        self.assertEqual(parse_command("lift")[1], {"distance_mm": 100.0})
        self.assertEqual(parse_command("lift 35")[1], {"distance_mm": 35.0})
        action, args, immediate = parse_command("pick 421.34 -356.7 690.43 60 firm")
        self.assertEqual((action, immediate), ("pick", False))
        self.assertEqual(args, {
            "x": 421.34, "y": -356.7, "z": 690.43, "width_mm": 60.0, "unit": "mm",
            "force_level": "firm",
        })

    def test_bad_commands_are_rejected_without_sending_requests(self):
        for line in ("width", "target 1 2", "pick 1 2 3", "lift 1 2", "nope",
                     "pick 1 2 3 60 ultra", "force hard", "status extra"):
            with self.subTest(line=line), self.assertRaises(ValueError):
                parse_command(line)


class FakeMCPServer:
    def __init__(self):
        self.calls = []
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                return

            def do_POST(self):
                length = int(self.headers.get("Content-Length", 0))
                payload = json.loads(self.rfile.read(length))
                params = payload.get("params") or {}
                outer.calls.append(("headers", dict(self.headers)))
                outer.calls.append(("rpc", payload))
                if params.get("name") != "grasp":
                    result = {"error": "wrong tool"}
                else:
                    result = {"state": "ok", "echo": params.get("arguments")}
                body = json.dumps({
                    "jsonrpc": "2.0", "id": payload.get("id"),
                    "result": {"content": [{"type": "text", "text": json.dumps(result)}]},
                }).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.server.server_address[1]}/mcp"

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)


class MCPClientTest(unittest.TestCase):
    def test_client_sends_mcp_tool_call_and_decodes_json_content(self):
        server = FakeMCPServer()
        self.addCleanup(server.close)
        client = MCPClient(server.url, timeout_s=5.0)
        result = client.call("set_target", {"x": 1.0, "y": 2.0, "z": 3.0, "unit": "mm"})
        self.assertEqual(result["state"], "ok")
        self.assertEqual(result["echo"]["action"], "set_target")
        rpc_calls = [payload for kind, payload in server.calls if kind == "rpc"]
        self.assertEqual(len(rpc_calls), 1)
        self.assertEqual(rpc_calls[0]["method"], "tools/call")
        self.assertEqual(rpc_calls[0]["params"]["name"], "grasp")
        self.assertTrue(rpc_calls[0]["id"] != rpc_calls[0]["params"].get("id"))
        # local-only loopback handler rejects any browser Origin header.
        headers = [value for kind, value in server.calls if kind == "headers"][0]
        self.assertNotIn("Origin", headers)

    def test_client_reports_unreachable_driver_with_actionable_error(self):
        client = MCPClient("http://127.0.0.1:1/mcp", timeout_s=0.5)
        with self.assertRaises(RuntimeError) as captured:
            client.call("status")
        self.assertIn("cannot reach Panther driver", str(captured.exception))


class FakeCLIClient:
    def __init__(self):
        self.calls = []
        self.timeout_s = 5.0

    def call(self, action, args=None, *, timeout_s=None, tool="grasp"):
        self.calls.append((action, dict(args or {})))
        if action == "status":
            return {
                "state": "ok", "dry_run": True, "frame": "base_link", "moving": False,
                "target": None, "width_mm": None, "force_level": "medium",
                "joints_right_deg": [0.0] * 8, "joint_state_source": "dry_run nominal seed",
                "gripper": {"right": {"fresh": False}, "held_sides": []},
                "history_records": 0, "undoable": False, "workspace_verified": False,
                "arm_servo": {"state": "idle", "dry_run": True, "local_mode": False},
            }
        if action == "mode":
            return {"state": "ok", "message": "LIVE MODE requested", "dry_run": args.get("dry_run")}
        return {"state": "ok"}


class ModeFlowTest(unittest.TestCase):
    def test_live_mode_confirms_once_and_sends_single_mode_request(self):
        client = FakeCLIClient()
        out = io.StringIO()
        cli = GraspCLI(client, live=True, confirm_live=True, stdout=out)
        self.assertTrue(cli._connect_and_mode())
        self.assertEqual(client.calls[0][0], "status")
        self.assertEqual(client.calls[1], ("mode", {"dry_run": False, "confirm": "LIVE"}))
        self.assertEqual(sum(1 for action, _ in client.calls if action == "mode"), 1)
        self.assertIn("LIVE", out.getvalue())

    def test_default_dry_run_does_not_require_live_confirmation(self):
        client = FakeCLIClient()
        cli = GraspCLI(client, live=False, stdout=io.StringIO())
        self.assertTrue(cli._connect_and_mode())
        self.assertEqual(client.calls[-1], ("mode", {"dry_run": True}))
        self.assertFalse(any(args.get("confirm") for action, args in client.calls if action == "mode"))

    def test_status_formatter_is_readable_and_does_not_claim_live(self):
        client = FakeCLIClient()
        out = io.StringIO()
        cli = GraspCLI(client, stdout=out)
        cli._render("status", client.call("status"))
        text = out.getvalue()
        self.assertIn("mode=DRY-RUN", text)
        self.assertIn("frame=base_link", text)
        self.assertIn("workspace_verified=False", text)


if __name__ == "__main__":
    unittest.main()
