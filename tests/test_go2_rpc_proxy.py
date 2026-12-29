"""Go2 RPC request pairing without spawning workers or loading the SDK."""

from collections import deque
import queue
import threading
import time
from unittest import mock

import pytest

from unitree.go2 import rpc_proxy


@pytest.fixture
def proxy():
    with mock.patch.object(rpc_proxy.multiprocessing, "get_context") as context:
        context.return_value.Queue.side_effect = [queue.Queue(), mock.Mock(), queue.Queue(), mock.Mock()]
        context.return_value.Process.side_effect = [mock.Mock(), mock.Mock()]
        return rpc_proxy.RpcProxy()


def test_expired_move_returns_a_quiet_error_without_running(proxy, capsys):
    client = mock.Mock()
    cmd = {"id": 1, "client": "sport", "method": "Move",
           "args": (0.1, 0, 0), "deadline": time.monotonic() - 1}
    reply = rpc_proxy._execute_rpc(client, cmd, has_newer=False)
    assert reply["id"] == 1 and "error" in reply
    proxy._sport._result_q.get.return_value = reply
    assert proxy.Move(0.1, 0, 0, timeout=0.5) == 3104
    client.Move.assert_not_called()
    assert capsys.readouterr().out == ""


def test_only_the_last_expired_stop_move_runs():
    client = mock.Mock()
    client.StopMove.return_value = 0
    commands = queue.Queue()
    stale = {"id": 1, "client": "sport", "method": "StopMove", "deadline": time.monotonic() - 1}
    commands.put(stale)
    commands.put({**stale, "id": 2})
    pending = deque()

    first = rpc_proxy._next_command(commands, pending)
    reply = rpc_proxy._execute_rpc(client, first, has_newer=any(item is not None for item in pending))
    assert reply["id"] == 1 and "error" in reply
    assert client.mock_calls == []

    second = rpc_proxy._next_command(commands, pending)
    assert rpc_proxy._execute_rpc(
        client, second, has_newer=any(item is not None for item in pending)) == {"id": 2, "result": 0}
    assert client.mock_calls == [mock.call.SetTimeout(0.5), mock.call.StopMove()]


def test_expired_stop_move_runs_even_if_queue_empty_lies_or_shutdown_follows():
    class LyingEmptyQueue(queue.Queue):
        def empty(self):
            return False

    client = mock.Mock()
    client.StopMove.return_value = 0
    commands = LyingEmptyQueue()
    commands.put({"id": 1, "client": "sport", "method": "StopMove", "deadline": time.monotonic() - 1})
    commands.put(None)  # shutdown sentinel behind the expired StopMove
    pending = deque()

    cmd = rpc_proxy._next_command(commands, pending)
    has_newer = any(item is not None for item in pending)
    assert has_newer is False
    assert rpc_proxy._execute_rpc(client, cmd, has_newer=has_newer) == {"id": 1, "result": 0}
    assert client.mock_calls == [mock.call.SetTimeout(0.5), mock.call.StopMove()]
    assert rpc_proxy._next_command(commands, pending) is None


def test_expired_damp_runs_even_when_another_command_is_queued():
    client = mock.Mock()
    client.Damp.return_value = 0
    damp = {"id": 1, "client": "sport", "method": "Damp", "deadline": time.monotonic() - 1}
    assert rpc_proxy._execute_rpc(client, damp, has_newer=True) == {"id": 1, "result": 0}
    assert client.mock_calls == [mock.call.SetTimeout(0.5), mock.call.Damp()]


def test_sport_timeout_uses_remaining_time_and_resets_for_default_call(proxy):
    client = mock.Mock()
    client.StopMove.return_value = client.StandUp.return_value = 0
    commands = proxy._sport._cmd_q
    proxy._sport._result_q.get.side_effect = lambda timeout: rpc_proxy._execute_rpc(
        client, commands.get_nowait(), has_newer=False)
    with mock.patch.object(rpc_proxy, "time") as clock:
        clock.monotonic.side_effect = [10, 10, 10.375, 11, 11, 11]
        assert proxy.StopMove(timeout=0.5) == 0
        assert proxy.StandUp() == 0
    assert client.mock_calls == [mock.call.SetTimeout(0.125), mock.call.StopMove(),
                                 mock.call.SetTimeout(10.0), mock.call.StandUp()]


def test_lost_stop_reply_only_blocks_one_caller_timeout(proxy):
    client = mock.Mock()
    commands = proxy._sport._cmd_q
    proxy._sport._result_q = queue.Queue()

    def stop_move():
        if client.StopMove.call_count == 1:
            time.sleep(client.SetTimeout.call_args.args[0])
            return 3104
        return 0

    def worker():
        pending = deque()
        for _ in range(2):
            cmd = rpc_proxy._next_command(commands, pending)
            has_newer = any(item is not None for item in pending)
            proxy._sport._result_q.put(rpc_proxy._execute_rpc(client, cmd, has_newer=has_newer))

    client.StopMove.side_effect = stop_move
    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    start = time.monotonic()
    assert proxy.StopMove(timeout=0.1) == 3104
    assert proxy.StopMove(timeout=0.1) == 0
    assert 0.08 <= time.monotonic() - start < 0.5
    thread.join(timeout=1)


def test_expired_other_lane_move_still_runs_without_setting_timeout():
    client = mock.Mock()
    client.Move.return_value = 42
    cmd = {"id": 7, "client": "obstacles_avoid", "method": "Move",
           "args": (0.1, 0, 0), "deadline": time.monotonic() - 1}
    assert rpc_proxy._execute_rpc(client, cmd, has_newer=False) == {"id": 7, "result": 42}
    assert client.mock_calls == [mock.call.Move(0.1, 0, 0)]


@pytest.mark.parametrize("late", [{"result": 0}, {"error": "late error"}])
def test_a_timed_out_reply_is_skipped_by_the_next_call(proxy, late):
    proxy._sport._result_q.get.side_effect = queue.Empty
    assert proxy.StopMove(timeout=0.5) == 3104
    first = proxy._sport._cmd_q.get_nowait()["id"]
    proxy._sport._result_q.get.side_effect = [{"id": first, **late}, {"id": first + 1, "result": 42}]
    assert proxy.Move(0.1, 0, 0) == 42
    assert proxy._sport._cmd_q.get_nowait()["id"] == first + 1


def test_skipping_a_stale_reply_does_not_restart_the_stop_timeout(proxy):
    with mock.patch.object(rpc_proxy, "time") as clock:
        clock.monotonic.side_effect = [10, 10, 10.375]
        proxy._sport._result_q.get.side_effect = [{"id": -1, "result": 0}, queue.Empty]
        assert proxy.StopMove(timeout=0.5) == 3104
    assert proxy._sport._result_q.get.call_args_list == [mock.call(timeout=0.5), mock.call(timeout=0.125)]


@pytest.mark.parametrize("method,args", [("StopMove", ()), ("Move", (0.1, 0, 0))])
def test_servo_timeout_includes_waiting_for_another_rpc(proxy, method, args):
    proxy._sport._lock = mock.Mock()
    proxy._sport._lock.acquire.return_value = False
    assert getattr(proxy, method)(*args, timeout=0.5) == 3104
    proxy._sport._lock.acquire.assert_called_once_with(timeout=0.5)
    assert proxy._sport._cmd_q.empty()


def test_default_move_timeout_starts_after_acquiring_the_lock(proxy):
    proxy._sport._lock = mock.Mock()
    proxy._sport._result_q.get.return_value = {"id": 1, "result": 0}
    assert proxy.Move(0.1, 0, 0) == 0
    proxy._sport._lock.acquire.assert_called_once_with()


def test_any_short_rpc_timeout_bounds_the_lock_wait(proxy):
    proxy._sport._lock = mock.Mock()
    proxy._sport._lock.acquire.return_value = False
    assert proxy._call("sport", "Damp", timeout=0.5) is None
    proxy._sport._lock.acquire.assert_called_once_with(timeout=0.5)
    assert proxy._sport._cmd_q.empty()


def test_default_stop_move_keeps_its_bounded_default_lock_wait(proxy):
    proxy._sport._lock = mock.Mock()
    proxy._sport._lock.acquire.return_value = False
    assert proxy.StopMove() == 3104
    proxy._sport._lock.acquire.assert_called_once_with(timeout=rpc_proxy.DEFAULT_RPC_TIMEOUT_S)


def test_servo_calls_do_not_wait_for_the_other_lane(proxy):
    proxy._sport._result_q.get.side_effect = [{"id": 1, "result": 0}, {"id": 2, "result": 0}]
    with proxy._other._lock:
        assert proxy.StopMove(timeout=0.5) == 0
        assert proxy.Move(0.1, 0, 0, timeout=0.5) == 0
    assert proxy._sport._cmd_q.get_nowait()["method"] == "StopMove"
    assert proxy._sport._cmd_q.get_nowait()["method"] == "Move"
    assert proxy._other._cmd_q.empty()


@pytest.mark.parametrize("method,args,client", [
    ("Vui_GetVolume", (), "vui"),
    ("Video_GetImageSample", (), "video"),
    ("MSC_CheckMode", (), "motion_switcher"),
    ("OA_Move", (0.1, 0, 0), "obstacles_avoid"),
    ("Audio_PlayStop", ("app",), "audio"),
    ("AudioHub_Send", (4001, {}), "audiohub"),
])
def test_non_sport_clients_share_the_other_lane(proxy, method, args, client):
    proxy._other._result_q.get.return_value = {"id": 1, "result": 0}
    assert getattr(proxy, method)(*args) == 0
    assert proxy._other._cmd_q.get_nowait()["client"] == client
    assert proxy._sport._cmd_q.empty()


def test_request_ids_and_late_replies_are_independent_per_lane(proxy):
    proxy._other._result_q.get.side_effect = [
        queue.Empty, {"id": 1, "result": 42}, {"id": 2, "result": 7}]
    proxy._sport._result_q.get.side_effect = [{"id": 1, "result": 0}, {"id": 2, "result": 1}]
    assert proxy.Vui_SetVolume(10) == 3104
    assert proxy.StopMove(timeout=0.5) == 0
    assert proxy.Audio_PlayStop("app") == 7
    assert proxy.Move(0.1, 0, 0, timeout=0.5) == 1
    for lane in (proxy._sport, proxy._other):
        assert [lane._cmd_q.get_nowait()["id"] for _ in range(2)] == [1, 2]


def test_stop_signals_both_workers_before_a_failing_join(proxy):
    signals = []

    def fail_join(timeout):
        signals.append(proxy._sport._cmd_q.get_nowait())
        signals.append(proxy._other._cmd_q.get_nowait())
        raise RuntimeError("join failed")

    proxy._sport._proc.join.side_effect = fail_join
    proxy.stop()
    assert signals == [None, None]
    proxy._sport._proc.join.assert_called_once_with(timeout=3)
    proxy._other._proc.join.assert_called_once_with(timeout=3)


def test_stop_still_signals_the_other_worker_if_the_first_queue_fails(proxy):
    proxy._sport._cmd_q.put = mock.Mock(side_effect=OSError("queue closed"))
    proxy.stop()
    assert proxy._other._cmd_q.get_nowait() is None
    proxy._other._proc.join.assert_called_once_with(timeout=3)
