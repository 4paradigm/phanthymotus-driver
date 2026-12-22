"""Go2 RPC request pairing without spawning a worker or loading the SDK."""

import queue
from unittest import mock

import pytest

from unitree.go2 import rpc_proxy


@pytest.fixture
def proxy():
    with mock.patch.object(rpc_proxy.multiprocessing, "get_context") as context:
        context.return_value.Queue.side_effect = [queue.Queue(), mock.Mock()]
        return rpc_proxy.RpcProxy()


@pytest.mark.parametrize("late", [{"result": 0}, {"error": "late error"}])
def test_a_timed_out_reply_is_skipped_by_the_next_call(proxy, late):
    proxy._result_q.get.side_effect = queue.Empty
    assert proxy.StopMove(timeout=0.5) == 3104
    first = proxy._cmd_q.get_nowait()["id"]
    proxy._result_q.get.side_effect = [{"id": first, **late}, {"id": first + 1, "result": 42}]
    assert proxy.Move(0.1, 0, 0) == 42
    assert proxy._cmd_q.get_nowait()["id"] == first + 1


def test_skipping_a_stale_reply_does_not_restart_the_stop_timeout(proxy):
    with mock.patch.object(rpc_proxy, "time") as clock:
        clock.monotonic.side_effect = [10, 10, 10.375]
        proxy._result_q.get.side_effect = [{"id": -1, "result": 0}, queue.Empty]
        assert proxy.StopMove(timeout=0.5) == 3104
    assert proxy._result_q.get.call_args_list == [mock.call(timeout=0.5), mock.call(timeout=0.125)]


@pytest.mark.parametrize("method,args", [("StopMove", ()), ("Move", (0.1, 0, 0))])
def test_servo_timeout_includes_waiting_for_another_rpc(proxy, method, args):
    proxy._lock = mock.Mock()
    proxy._lock.acquire.return_value = False
    assert getattr(proxy, method)(*args, timeout=0.5) == 3104
    proxy._lock.acquire.assert_called_once_with(timeout=0.5)
    assert proxy._cmd_q.empty()


def test_default_move_timeout_starts_after_acquiring_the_lock(proxy):
    proxy._lock = mock.Mock()
    proxy._result_q.get.return_value = {"id": 1, "result": 0}
    assert proxy.Move(0.1, 0, 0) == 0
    proxy._lock.acquire.assert_called_once_with()


def test_any_short_rpc_timeout_bounds_the_lock_wait(proxy):
    proxy._lock = mock.Mock()
    proxy._lock.acquire.return_value = False
    assert proxy._call("sport", "Damp", timeout=0.5) is None
    proxy._lock.acquire.assert_called_once_with(timeout=0.5)
    assert proxy._cmd_q.empty()


def test_default_stop_move_keeps_its_bounded_default_lock_wait(proxy):
    proxy._lock = mock.Mock()
    proxy._lock.acquire.return_value = False
    assert proxy.StopMove() == 3104
    proxy._lock.acquire.assert_called_once_with(timeout=rpc_proxy.DEFAULT_RPC_TIMEOUT_S)
