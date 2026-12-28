"""Only a successful MCP admission write may release opted-in actions."""

import io
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from common.snapshot_archive import AdmittedAction
from common.vendor_runtime import DriverBundle, make_handler


class Admission(str):
    response_mark = "test_admission"
    require_response_write = True


def post(result, failure=None, *, plugin=None):
    events = []

    def write(body):
        events.append("write")
        if failure == "body":
            raise BrokenPipeError()
        return len(body) - 1 if failure == "short" else len(body)

    def flush():
        events.append("flush")
        if failure == "flush":
            raise ConnectionResetError()

    def record(event):
        return lambda value: events.append((event, type(value), value))

    card = SimpleNamespace(get_tool=lambda: {"name": "move", "type": "actuator"},
                           dispatch=lambda action, arguments: result,
                           response_sent=record("sent"), response_failed=record("failed"))
    bundle = DriverBundle([plugin, card] if plugin else [card])
    handler = object.__new__(make_handler(lambda: bundle, "test", "test"))
    request = json.dumps({"id": 1, "method": "tools/call", "params": {"name": "move"}}).encode()
    handler.path = "/mcp"
    handler.headers = {"Content-Length": str(len(request))}
    handler.rfile = io.BytesIO(request)
    handler.wfile = SimpleNamespace(write=write, flush=flush)
    handler.send_response = handler.send_header = Mock()
    handler.end_headers = Mock(side_effect=BrokenPipeError if failure == "headers" else None)
    handler.do_POST()
    return events


def test_only_notify_after_flush_and_once_per_distinct_admission():
    class OtherAdmission(Admission):
        response_mark = "other_admission"

    first = Admission("a")
    result = {"action_id": first, "echo": [first, Admission("a"), Admission("b"), "a", OtherAdmission("a")]}
    assert post(result) == [
        "write", "flush", ("sent", Admission, "a"), ("sent", Admission, "b"), ("sent", OtherAdmission, "a")]


@pytest.mark.parametrize(("failure", "attempts"), [
    ("headers", []), ("body", ["write"]), ("short", ["write"]), ("flush", ["write", "flush"]),
])
def test_write_failure_never_releases_admission_or_retries_the_response(failure, attempts):
    result = {"action_id": Admission("a"), "copy": [Admission("a")]}
    assert post(result, failure) == attempts + [("failed", Admission, "a")]


def test_encoding_failure_does_not_release_admission_when_error_response_is_sent():
    result = {"action_id": Admission("a"), "text": "\ud800"}
    assert post(result) == [("failed", Admission, "a"), "write"]


def test_legacy_gate_keeps_its_notification_even_on_a_failed_write():
    assert post({"id": AdmittedAction("a")}, "body") == ["write", ("sent", AdmittedAction, "a")]
    events = post({"ids": [Admission("a"), AdmittedAction("a")]}, "body")
    assert events[0] == "write"
    assert len(events) == 3
    assert ("sent", AdmittedAction, "a") in events
    assert ("failed", Admission, "a") in events


def test_no_failure_hook_never_falls_back_to_success():
    old = SimpleNamespace(get_tools=lambda: [], response_sent=Mock())
    assert post({"action_id": Admission("a")}, "body", plugin=old) == [
        "write", ("failed", Admission, "a")]
    old.response_sent.assert_not_called()


def test_bad_failure_hook_does_not_mask_another_plugin_or_release_it():
    broken = SimpleNamespace(get_tools=lambda: [], response_failed=Mock(side_effect=RuntimeError))
    assert post({"action_id": Admission("a")}, "body", plugin=broken) == [
        "write", ("failed", Admission, "a")]
    broken.response_failed.assert_called_once_with("a")
