"""Walking-mode wire protocol and switch safety, without ROS, SDK or hardware."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from functools import partial
import importlib
import json
from pathlib import Path
import socket
import struct
import sys
import threading
from types import SimpleNamespace

import pytest


def _load():
    path = str(Path(__file__).resolve().parents[1] / "noetix" / "bumi")
    sys.path.insert(0, path)
    try:
        return (importlib.import_module("walking_mode_client"),
                importlib.import_module("walking_mode"))
    finally:
        sys.path.remove(path)


client_module, backend_module = _load()
WIRE_MAGIC = b"\xbe\xba\xfe\xca\xef\xbe\xad\xde"


def _frame(data, *, kind=0):
    # The peer implements the wire independently; do not use encode_packet.
    body = data if isinstance(data, bytes) else json.dumps(data).encode("utf-8")
    return struct.pack("<8sII", WIRE_MAGIC, len(body), kind) + body + struct.pack("<I", len(body))


def _status(mode):
    return _frame({"cmd": "status", "data": {"status": mode}})


def _read_exact(connection, size):
    data = bytearray()
    while len(data) < size:
        part = connection.recv(size - len(data))
        if not part:
            raise EOFError
        data.extend(part)
    return bytes(data)


class FakeHighController:
    def __init__(self, mode=2):
        self.mode = mode
        self.joints = [SimpleNamespace(vel=0.0) for _ in range(21)]

    def get_mode(self):
        return self.mode

    def get_joint_state(self):
        return self.joints

    def publish_cmd(self, *_args):
        raise AssertionError("the walking-mode backend must not publish SDK commands")


class FakeLoco:
    def __init__(self):
        self.busy = False
        self.reserved = False
        self.preemptions = []

    @contextmanager
    def reserve_walking_mode(self):
        if self.busy:
            raise RuntimeError("chassis busy")
        self.reserved = True
        try:
            yield
        finally:
            self.reserved = False

    def _preempt_servo(self, reason):
        self.preemptions.append(reason)
        return True


class AppPeer:
    """One loopback peer; accept later requests too, to test cancellation reuse."""

    def __init__(self, high=None):
        self.high = high or FakeHighController()
        self.mode = self.high.mode
        self.requests = []
        self.queries = 0
        self.command_received = threading.Event()
        self.errors = []
        self.stop = threading.Event()
        self.connection = None
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.bind(("127.0.0.1", 0))
        self.port = self.listener.getsockname()[1]
        self.listener.listen()
        self.listener.settimeout(0.1)
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.reply = lambda connection, _index: connection.sendall(_status(self.mode))

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, exc_type, *_args):
        self.stop.set()
        self.listener.close()
        if self.connection is not None:
            try:
                self.connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self.thread.join(3)
        assert not self.thread.is_alive(), "fake TCP peer did not stop"
        if exc_type is None:
            assert not self.errors, self.errors

    def _serve(self):
        try:
            while not self.stop.is_set():
                try:
                    connection, address = self.listener.accept()
                except socket.timeout:
                    continue
                assert address[0] == "127.0.0.1"
                with connection:
                    self.connection = connection
                    connection.settimeout(3)
                    try:
                        while not self.stop.is_set():
                            header = _read_exact(connection, 16)
                            magic, size, kind = struct.unpack("<8sII", header)
                            assert magic == WIRE_MAGIC and kind == 0 and size <= 1024 * 1024
                            body = _read_exact(connection, size)
                            assert struct.unpack("<I", _read_exact(connection, 4))[0] == size
                            request = json.loads(body)
                            self.requests.append(request)
                            command = request["cmd"]
                            if command == "get_status":
                                self.queries += 1
                                self.reply(connection, self.queries)
                            else:
                                assert command in ("walk", "run"), request
                                self.mode = 2 if command == "walk" else 3
                                self.high.mode = self.mode
                                self.command_received.set()
                    except (EOFError, ConnectionResetError, BrokenPipeError):
                        pass
                    finally:
                        self.connection = None
        except OSError as error:
            if not self.stop.is_set():
                self.errors.append(error)
        except Exception as error:
            self.errors.append(error)


class SocketProxy:
    """Fault injection at the I/O boundary, keeping the actual TCP connection."""

    def __init__(self, connection):
        self.connection = connection
        self.recv_sizes = []
        self.sent = []
        self.before_send = lambda _data: None
        self.after_send = lambda _data: None

    def __getattr__(self, name):
        return getattr(self.connection, name)

    def sendall(self, data):
        self.before_send(data)
        self.connection.sendall(data)
        self.sent.append((json.loads(data[16:-4]), self.connection.gettimeout()))
        self.after_send(data)

    def recv(self, size):
        # Force partial reads even when the OS coalesces the peer's writes.
        self.recv_sizes.append(size)
        return self.connection.recv(min(size, 3))


@pytest.fixture
def proxied_sockets(monkeypatch):
    proxies = []

    def connect(address, timeout):
        assert address[0] == "127.0.0.1", "tests must never connect to a robot"
        proxy = SocketProxy(socket.create_connection(address, timeout))
        proxies.append(proxy)
        return proxy

    monkeypatch.setattr(client_module, "socket", SimpleNamespace(create_connection=connect))
    return proxies


@pytest.fixture
def make_backend(monkeypatch):
    def make(peer, **config):
        # Only redirect the port: exercise the real client and backend.
        monkeypatch.setattr(backend_module, "WalkingModeClient",
                            partial(client_module.WalkingModeClient, port=peer.port))
        loco = FakeLoco()
        plugin = backend_module.WalkingModePlugin(
            {"app_host": "127.0.0.1", "query_timeout_s": 1,
             "verify_timeout_s": 2, **config}, peer.high, loco)
        return plugin, loco

    return make


def _switch(plugin, model="whole_body"):
    return plugin.dispatch("walking_mode", {"walking_model": model})


@pytest.mark.parametrize("data, body", [
    ({"cmd": "run"}, b'{"cmd":"run"}'),
    ({"text": "你好"}, '{"text":"你好"}'.encode("utf-8")),
])
def test_packet_header_and_trailer_count_utf8_bytes(data, body):
    packet = client_module.encode_packet(data)
    assert packet[:8] == WIRE_MAGIC
    assert struct.unpack("<II", packet[8:16]) == (len(body), 0)
    assert packet[16:-4] == body
    assert struct.unpack("<I", packet[-4:])[0] == len(body)


def test_fragmented_reply_and_unrelated_frames(proxied_sockets):
    with AppPeer() as peer:
        peer.reply = lambda connection, _index: connection.sendall(
            _frame(b"not JSON", kind=7) + _frame({"cmd": "ack"}) + _status(3))
        with client_module.WalkingModeClient("127.0.0.1", peer.port) as client:
            assert client.get_status() == 3
    assert peer.requests == [{"cmd": "get_status"}]
    assert len(proxied_sockets[0].recv_sizes) > 10


@pytest.mark.parametrize("packet, message", [
    (b"badmagic" + _status(3)[8:], "magic"),
    (struct.pack("<8sII", WIRE_MAGIC, 1024 * 1024 + 1, 0), "exceeds"),
    (_status(3)[:-4] + struct.pack("<I", 1), "trailer"),
    (_status(3)[:7], "complete frame"),
    (_status(3)[:18], "complete frame"),
    (_status(3)[:-2], "complete frame"),
    (_frame(b"{not JSON"), "Expecting"),
])
def test_corrupt_or_truncated_tcp_reply_is_rejected(packet, message):
    with AppPeer() as peer:
        def reply(connection, _index):
            connection.sendall(packet)
            connection.shutdown(socket.SHUT_WR)

        peer.reply = reply
        with client_module.WalkingModeClient("127.0.0.1", peer.port) as client:
            with pytest.raises(ValueError, match=message):
                client.get_status()


@pytest.mark.parametrize("mode", [None, True, "3", 3.0])
def test_status_requires_an_integer_mode(mode):
    with AppPeer() as peer:
        peer.reply = lambda connection, _index: connection.sendall(_status(mode))
        with client_module.WalkingModeClient("127.0.0.1", peer.port) as client:
            with pytest.raises(client_module.AppProtocolError, match="integer"):
                client.get_status()


@pytest.mark.parametrize("model, wanted, command", [
    ("lower_body", 2, "walk"), ("whole_body", 3, "run"),
])
def test_real_backend_sends_once_and_requires_two_matching_reads(make_backend, model, wanted, command):
    with AppPeer(FakeHighController(5 - wanted)) as peer:
        plugin, loco = make_backend(peer)
        assert peer.requests == []  # construction is not a mode change
        result = _switch(plugin, model)
        assert result["state"] == "completed" and result["mode_verified"] is True
        assert result["command_sent"] is True
        assert result["app_workmode"] == result["observed_workmode"] == wanted
        assert peer.requests == [{"cmd": "get_status"}, {"cmd": command},
                                 {"cmd": "get_status"}, {"cmd": "get_status"}]
        assert loco.preemptions == ["walking_mode"] and not loco.reserved


@pytest.mark.parametrize("model, mode", [("lower_body", 2), ("whole_body", 3)])
def test_already_selected_mode_does_not_send_or_preempt(make_backend, model, mode):
    with AppPeer(FakeHighController(mode)) as peer:
        plugin, loco = make_backend(peer)
        result = _switch(plugin, model)
        assert result["state"] == "completed" and result["mode_verified"] is True
        assert result["command_sent"] is False
        assert peer.requests == [{"cmd": "get_status"}]
        assert not loco.preemptions and not loco.reserved


@pytest.mark.parametrize("app_mode, code", [
    (True, "mode_switch_failed"), (None, "mode_switch_failed"),
    ("2", "mode_switch_failed"), (26, "feedback_mismatch"), (3, "feedback_mismatch"),
])
def test_bad_initial_app_feedback_never_sends(make_backend, app_mode, code):
    with AppPeer() as peer:
        peer.reply = lambda connection, _index: connection.sendall(_status(app_mode))
        plugin, loco = make_backend(peer)
        result = _switch(plugin)
        assert result["code"] == code
        assert result["command_sent"] is False and result["mode_verified"] is False
        assert not result.get("command_may_have_been_sent", False)
        assert peer.requests == [{"cmd": "get_status"}]
        assert not loco.preemptions and not loco.reserved


@pytest.mark.parametrize("mode, code", [
    (1, "invalid_workmode"), (26, "invalid_workmode"), (30, "invalid_workmode"),
    (None, "mode_switch_failed"), (float("nan"), "mode_switch_failed"),
])
def test_invalid_sdk_feedback_never_connects(make_backend, mode, code):
    with AppPeer(FakeHighController(mode)) as peer:
        plugin, loco = make_backend(peer)
        result = _switch(plugin)
        assert result["code"] == code and result["command_sent"] is False
        assert peer.requests == [] and not loco.reserved


@pytest.mark.parametrize("count, velocity", [
    (20, 0.0), (21, 0.15), (21, -0.15), (21, float("nan")), (21, float("inf")),
])
def test_incomplete_or_moving_joint_feedback_prevents_send(make_backend, count, velocity):
    with AppPeer() as peer:
        peer.high.joints = [SimpleNamespace(vel=velocity) for _ in range(count)]
        plugin, loco = make_backend(peer)
        result = _switch(plugin)
        assert result["state"] == "error" and result["command_sent"] is False
        assert result["command_may_have_been_sent"] is False
        assert peer.requests == [{"cmd": "get_status"}] and not loco.reserved


def test_sdk_mode_change_during_preflight_prevents_send(make_backend):
    with AppPeer() as peer:
        modes = iter([2, 2, 3])
        peer.high.get_mode = lambda: next(modes)
        plugin, _loco = make_backend(peer)
        result = _switch(plugin)
        assert result["code"] == "workmode_changed" and not result["command_sent"]
        assert peer.requests == [{"cmd": "get_status"}]


def test_busy_chassis_prevents_connection(make_backend):
    with AppPeer() as peer:
        plugin, loco = make_backend(peer)
        loco.busy = True
        result = _switch(plugin)
        assert result["code"] == "preflight_failed" and not result["command_sent"]
        assert peer.requests == [] and not loco.reserved


@pytest.mark.parametrize("mismatch", ["app", "sdk"])
def test_confirmation_requires_consecutive_app_and_sdk_matches(make_backend, mismatch):
    sequence = [(2, 2), (3, 3), (2, 3) if mismatch == "app" else (3, 2), (3, 3), (3, 3)]
    with AppPeer() as peer:
        def reply(connection, index):
            app_mode, peer.high.mode = sequence[index - 1]
            connection.sendall(_status(app_mode))

        peer.reply = reply
        plugin, _loco = make_backend(peer)
        result = _switch(plugin)
        assert result["state"] == "completed"
        assert peer.queries == len(sequence)
        assert peer.requests.count({"cmd": "run"}) == 1


def test_one_matching_read_followed_by_disconnect_is_not_success(make_backend):
    with AppPeer() as peer:
        def reply(connection, index):
            if index == 3:
                connection.shutdown(socket.SHUT_WR)
            else:
                connection.sendall(_status(peer.mode))

        peer.reply = reply
        plugin, _loco = make_backend(peer)
        result = _switch(plugin)
        assert result["state"] == "error" and not result["mode_verified"]
        assert result["command_sent"] is True
        assert peer.requests.count({"cmd": "run"}) == 1
        assert peer.queries == 3


@pytest.mark.parametrize("source", ["app", "sdk"])
def test_protection_during_confirmation_fails_without_retry(make_backend, source):
    with AppPeer() as peer:
        def reply(connection, index):
            if index > 1 and source == "sdk":
                peer.high.mode = 26
            mode = 26 if index > 1 and source == "app" else peer.mode
            connection.sendall(_status(mode))

        peer.reply = reply
        plugin, _loco = make_backend(peer)
        result = _switch(plugin)
        assert result["code"] == "protection" and result["command_sent"] is True
        assert result["mode_verified"] is False
        assert peer.requests.count({"cmd": "run"}) == 1
        assert peer.queries == 2


@pytest.mark.parametrize("model", [None, {}, 3, "run"])
def test_invalid_selection_never_connects(make_backend, model):
    with AppPeer() as peer:
        plugin, _loco = make_backend(peer)
        result = _switch(plugin, model)
        assert result["code"] == "invalid_walking_model" and not result["command_sent"]
        assert peer.requests == []


def test_busy_request_cannot_clear_cancellation_before_write(make_backend):
    entered, release = threading.Event(), threading.Event()
    with AppPeer() as peer, ThreadPoolExecutor(max_workers=1) as pool:
        def reply(connection, _index):
            entered.set()
            assert release.wait(3)
            connection.sendall(_status(peer.mode))

        peer.reply = reply
        plugin, loco = make_backend(peer, query_timeout_s=5, verify_timeout_s=5)
        future = pool.submit(_switch, plugin)
        try:
            assert entered.wait(2)
            with plugin.cancel_and_brake():
                pass
            busy = _switch(plugin, "lower_body")
            assert busy["code"] == "busy"
        finally:
            release.set()
        result = future.result(timeout=3)
        assert result["code"] == "cancelled" and not result["command_sent"]
        assert peer.requests == [{"cmd": "get_status"}]
        assert not loco.preemptions and not loco.reserved


@pytest.mark.parametrize("cancel_action", ["pause", "stop", "stop_stream", "stop_move"])
@pytest.mark.parametrize("initial_mode, model", [(2, "whole_body"), (3, "lower_body")])
def test_stop_before_servo_enters_backend_preserves_cancellation(
        make_backend, monkeypatch, cancel_action, initial_mode, model):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "noetix" / "bumi"))
    from loco_servo import DEFAULTS, LocoServoPlugin

    entered, release = threading.Event(), threading.Event()
    with AppPeer(FakeHighController(initial_mode)) as peer, ThreadPoolExecutor(max_workers=1) as pool:
        backend, loco = make_backend(peer)
        loco._walking_mode = backend
        monkeypatch.setattr(loco, "attach_servo", lambda _servo: None, raising=False)

        def brake():
            with backend.cancel_and_brake():
                pass

        loco._stop_move = brake
        servo = LocoServoPlugin({"dry_run": True, "whole_body_calibration": DEFAULTS},
                                "test", None, peer.high, loco_plugin=loco)
        servo._select_walking_model("lower_body" if initial_mode == 2 else "whole_body")
        servo._running = servo._paused = True
        dispatch = backend.dispatch

        def delayed_dispatch(*args, **kwargs):
            entered.set()
            assert release.wait(3)
            return dispatch(*args, **kwargs)

        monkeypatch.setattr(backend, "dispatch", delayed_dispatch)
        # A previous stop must not permanently prevent fresh requests.
        brake()
        future = pool.submit(servo.dispatch, "walking_mode", {"walking_model": model})
        try:
            assert entered.wait(2)
            if cancel_action == "stop_move":
                brake()
            else:
                stopped = servo.dispatch(cancel_action, {})
                assert stopped["state"] == ("paused" if cancel_action == "pause" else "idle")
        finally:
            release.set()
        result = future.result(timeout=3)
        assert result.get("code") == "cancelled"
        assert result["command_sent"] is False and result["mode_verified"] is False
        assert peer.requests == [] and peer.high.mode == initial_mode
        retry = servo.dispatch("walking_mode", {"walking_model": model})
        assert retry["state"] == "completed" and retry["mode_verified"] is True
        servo.dispatch("stop", {})


def test_cancel_during_second_confirmation_cannot_report_success_and_allows_retry(make_backend):
    entered, release = threading.Event(), threading.Event()
    with AppPeer() as peer, ThreadPoolExecutor(max_workers=1) as pool:
        def reply(connection, index):
            if index == 3:
                entered.set()
                assert release.wait(3)
            connection.sendall(_status(peer.mode))

        peer.reply = reply
        plugin, loco = make_backend(peer, query_timeout_s=5, verify_timeout_s=5)
        future = pool.submit(_switch, plugin)
        try:
            assert entered.wait(2)
            with plugin.cancel_and_brake():
                pass
        finally:
            release.set()
        result = future.result(timeout=3)
        assert result["code"] == "cancelled" and result["command_sent"] is True
        assert result["mode_verified"] is False and not loco.reserved
        assert "command_may_have_been_sent" not in result  # reply returned; no I/O exception
        assert peer.queries == 3
        # A later call through the same shared backend needs no start/reset.
        retry = _switch(plugin, "lower_body")
        assert retry["state"] == "completed" and retry["mode_verified"] is True
        assert [r for r in peer.requests if r["cmd"] != "get_status"] == [
            {"cmd": "run"}, {"cmd": "walk"}]


def test_cancel_and_brake_wait_for_inflight_write(make_backend, proxied_sockets):
    entered, release = threading.Event(), threading.Event()
    stop_requested, stop_done = threading.Event(), threading.Event()
    order = []
    with AppPeer() as peer, ThreadPoolExecutor(max_workers=2) as pool:
        def before_send(data):
            if json.loads(data[16:-4])["cmd"] == "run":
                entered.set()
                assert release.wait(3)

        def after_send(data):
            if json.loads(data[16:-4])["cmd"] == "run":
                order.append("sent")

        def reply(connection, index):
            if index == 1:
                proxied_sockets[0].before_send = before_send
                proxied_sockets[0].after_send = after_send
            else:
                assert stop_done.wait(2)
            connection.sendall(_status(peer.mode))

        peer.reply = reply
        plugin, _loco = make_backend(peer, query_timeout_s=5, verify_timeout_s=5)

        def brake():
            stop_requested.set()
            with plugin.cancel_and_brake():
                order.append("braked")
            stop_done.set()

        future = pool.submit(_switch, plugin)
        try:
            assert entered.wait(2)
            stopping = pool.submit(brake)
            assert stop_requested.wait(2)
            assert not stop_done.wait(0.05), "brake returned before the in-flight write"
        finally:
            release.set()
        stopping.result(timeout=3)
        result = future.result(timeout=3)
        assert result["code"] == "cancelled" and result["command_sent"] is True
        assert order == ["sent", "braked"]
        assert peer.requests.count({"cmd": "run"}) == 1


@pytest.mark.parametrize("when", ["before", "after"])
@pytest.mark.parametrize("model, initial, command", [
    ("lower_body", 3, "walk"), ("whole_body", 2, "run"),
])
def test_ambiguous_command_write_is_reported_and_never_retried(
        make_backend, proxied_sockets, when, model, initial, command):
    send_timeouts = []
    with AppPeer(FakeHighController(initial)) as peer:
        def fail(data):
            if json.loads(data[16:-4])["cmd"] == command:
                send_timeouts.append(proxied_sockets[0].gettimeout())
                raise TimeoutError("write outcome unknown")

        def reply(connection, _index):
            setattr(proxied_sockets[0], when + "_send", fail)
            connection.sendall(_status(peer.mode))

        peer.reply = reply
        plugin, _loco = make_backend(peer)
        result = _switch(plugin, model)
        assert result["code"] == "mode_switch_failed"
        assert result["command_sent"] is False and result["mode_verified"] is False
        assert result["command_may_have_been_sent"] is True
        assert send_timeouts == [pytest.approx(0.1)]
        if when == "after":
            assert peer.command_received.wait(2)
            assert peer.requests == [{"cmd": "get_status"}, {"cmd": command}]
            assert peer.mode == peer.high.mode == 5 - initial
        else:
            assert peer.requests == [{"cmd": "get_status"}]


def test_connection_failure_is_not_reported_as_an_attempted_write(make_backend, monkeypatch):
    def unavailable(_address, _timeout):
        raise ConnectionRefusedError("fake peer unavailable")

    monkeypatch.setattr(client_module, "socket", SimpleNamespace(create_connection=unavailable))
    with AppPeer() as peer:
        plugin, _loco = make_backend(peer)
        result = _switch(plugin)
        assert result["code"] == "mode_switch_failed" and not result["command_sent"]
        assert result["command_may_have_been_sent"] is False
        assert peer.requests == []


def test_confirmation_deadline_caps_tcp_queries_and_rejects_late_reply(
        make_backend, proxied_sockets, monkeypatch):
    now = [1000.0]
    clock = SimpleNamespace(monotonic=lambda: now[0])
    monkeypatch.setattr(client_module, "time", clock)
    monkeypatch.setattr(backend_module, "time", clock)
    with AppPeer() as peer:
        def reply(connection, index):
            if index == 3:
                now[0] += 0.21
            connection.sendall(_status(peer.mode))

        peer.reply = reply
        plugin, _loco = make_backend(peer, query_timeout_s=1, verify_timeout_s=0.2)
        result = _switch(plugin)
        assert result["state"] == "error" and result["command_sent"] is True
        assert result["mode_verified"] is False
        queries = [timeout for request, timeout in proxied_sockets[0].sent
                   if request["cmd"] == "get_status"]
        assert queries == pytest.approx([1, 0.2, 0.2])
        assert peer.requests.count({"cmd": "run"}) == 1


def test_late_sdk_read_cannot_commit_success_after_confirmation_deadline(make_backend, monkeypatch):
    now = [1000.0]
    clock = SimpleNamespace(monotonic=lambda: now[0])
    monkeypatch.setattr(client_module, "time", clock)
    monkeypatch.setattr(backend_module, "time", clock)
    with AppPeer() as peer:
        reads = []

        def get_mode():
            reads.append(peer.high.mode)
            if len(reads) == 5:  # second post-command SDK confirmation
                now[0] += 0.21
            return peer.high.mode

        peer.high.get_mode = get_mode
        plugin, _loco = make_backend(peer, verify_timeout_s=0.2)
        result = _switch(plugin)
        assert result["code"] == "mode_not_confirmed" and result["command_sent"] is True
        assert result["mode_verified"] is False
        assert reads == [2, 2, 2, 3, 3]
        assert peer.queries == 3
