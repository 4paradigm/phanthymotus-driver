"""Q5 MCP handler: an admitted recording's completion is held until the reply.

Q5 keeps its own ``make_handler``, so the reply-mark release that other drivers
get from ``common.vendor_runtime.make_handler`` has to be exercised here: if it
regresses, ``RecordingSlot._gate.wait`` times out and every ``record_video``
completion is delayed 10 s without any test failing.
"""

import importlib.util
import io
import json
import sys
from pathlib import Path

import pytest

BUNDLE = Path(__file__).resolve().parents[1] / "robotera" / "q5_bundle"
if str(BUNDLE) not in sys.path:
    sys.path.insert(0, str(BUNDLE))

_spec = importlib.util.spec_from_file_location("q5_vision_main", BUNDLE / "main.py")
q5_main = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(q5_main)

import vision_capture  # noqa: E402  (needs the bundle dir on sys.path)


class _Worker:
    _running = True

    def wait_for_frame(self, kind, after_sequence=None, timeout_s=5.0):
        del kind, after_sequence, timeout_s
        return {"data": b"\xff\xd8frame\xff\xd9", "timestamp_ms": 0}, 1


class _Client:
    def __init__(self):
        self.camera_worker = _Worker()


def _post(bundle, payload):
    """Drive the real handler for one JSON-RPC request; return the parsed reply."""
    handler_type = q5_main.make_handler()
    handler = handler_type.__new__(handler_type)
    handler.path = "/mcp"
    body = json.dumps(payload).encode()
    handler.headers = {"Content-Length": str(len(body))}
    handler.rfile = io.BytesIO(body)
    handler.wfile = io.BytesIO()
    handler.send_response = lambda *args, **kwargs: None
    handler.send_header = lambda *args, **kwargs: None
    handler.end_headers = lambda: None
    handler.do_POST()
    return json.loads(handler.wfile.getvalue().decode())


def _bundle_with(plugin):
    bundle = q5_main.Q5Bundle({"plugins": {}}, "test", None, None)
    bundle.plugins.append(plugin)
    return bundle


def test_handler_releases_the_completion_gate_of_an_admitted_recording(tmp_path, monkeypatch):
    plugin = vision_capture.Plugin({"output_dir": str(tmp_path)}, "test", None, _Client())
    plugin._record = lambda session: {"ok": False, "code": "RECORD_CANCELLED"}
    bundle = _bundle_with(plugin)
    monkeypatch.setattr(q5_main, "_bundle", bundle)
    monkeypatch.setattr(vision_capture, "_acp_notify", lambda *args: None)

    reply = _post(bundle, {
        "jsonrpc": "2.0", "id": 1, "method": "tools/call",
        "params": {"name": "vision_capture",
                   "arguments": {"action": "record_video", "duration_s": 1}},
    })

    result = json.loads(reply["result"]["content"][0]["text"])
    action_id = result["action_id"]
    assert action_id.startswith("vision_capture_record_video_")
    # The handler released the mark while writing the reply: without that the
    # slot's gate would still be open and this wait would time out.
    assert plugin._recorder._gate.wait(action_id, timeout=0.05) is True


def test_handler_leaves_the_gate_open_without_the_reply_mark(tmp_path):
    """Control: the same call without mark handling keeps the gate waiting."""
    plugin = vision_capture.Plugin({"output_dir": str(tmp_path)}, "test", None, _Client())
    plugin._record = lambda session: {"ok": False, "code": "RECORD_CANCELLED"}
    result = plugin.dispatch("record_video", {"duration_s": 1})
    assert result["ok"] is True
    assert plugin._recorder._gate.wait(result["action_id"], timeout=0.05) is False
    plugin.response_sent(result["action_id"])


@pytest.mark.parametrize("action_id", [None, ""])
def test_action_response_sent_ignores_empty_ids(action_id):
    plugin = vision_capture.Plugin({"output_dir": "/tmp/q5-none"}, "test", None, _Client())
    bundle = _bundle_with(plugin)
    bundle.action_response_sent(action_id)  # must not raise


def test_action_response_sent_contains_a_failing_hook():
    class Boom:
        def response_sent(self, action_id):
            raise RuntimeError("hook failed")

    bundle = _bundle_with(Boom())
    bundle.action_response_sent("any-id")  # must not raise: reply is already sent
