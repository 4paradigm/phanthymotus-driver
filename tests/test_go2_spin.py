"""Go2 bundle spin and timer teardown without ROS or the Unitree SDK."""

from __future__ import annotations

import ast
import sys
import time
import traceback
from unittest.mock import Mock, call, patch

import pytest

from go2_loco_servo_fakes import BUNDLE, card, loco_servo
from common.config_errors import ConfigErrorAdapter


class InvalidHandle(Exception):
    pass


def load_main():
    tree = ast.parse((BUNDLE / "main.py").read_text(encoding="utf-8"))
    body = [n for n in tree.body
            if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in (
                "_spin_forever", "Go2DeviceBundle", "main")
            or isinstance(n, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == "_SPIN_ERROR_LIMIT" for t in n.targets)]
    ns = {"time": time, "traceback": traceback}
    exec(compile(ast.Module(body=body, type_ignores=[]), "main.py", "exec"), ns)
    return ns


spin_forever = load_main()["_spin_forever"]


def run_spins(outcomes, on_fault, recoverable=InvalidHandle):
    # End on a success so ok() stays true while handling the last error.
    executor = Mock()
    executor.spin_once.side_effect = outcomes + [None]
    sleeps = []
    spin_forever(executor, lambda: executor.spin_once.call_count <= len(outcomes),
                 recoverable, on_fault, sleeps.append)
    assert executor.spin_once.call_args_list == [call(timeout_sec=0.1)] * (len(outcomes) + 1)
    assert sleeps == [0.05] * sum(outcome is not None for outcome in outcomes)


def test_spin_skips_one_destroyed_handle(capsys):
    on_fault = Mock()
    run_spins([InvalidHandle("node destroyed")], on_fault)
    on_fault.assert_not_called()
    assert "InvalidHandle: node destroyed" in capsys.readouterr().out


def test_success_resets_the_consecutive_error_count():
    on_fault = Mock()
    errors = [InvalidHandle("stale") for _ in range(9)]
    run_spins(errors + [None] + errors, on_fault, recoverable=(ValueError, InvalidHandle))
    on_fault.assert_not_called()


def test_spin_reports_the_tenth_and_each_further_consecutive_error():
    on_fault = Mock()
    run_spins([InvalidHandle(f"stale {i}") for i in range(1, 13)], on_fault)
    assert on_fault.call_args_list == [
        call(f"ROS 收消息线程异常：InvalidHandle: stale {i}") for i in (10, 11, 12)]


def test_spin_continues_after_callback_error():
    on_fault = Mock()
    run_spins([None, RuntimeError("callback failed")], on_fault)
    on_fault.assert_called_once_with("ROS 收消息线程异常：RuntimeError: callback failed")


def test_spin_logs_a_failed_fault_handler_and_keeps_retrying(capsys):
    on_fault = Mock(side_effect=[ValueError("stop failed"), None])
    run_spins([RuntimeError("first"), RuntimeError("second")], on_fault)
    assert on_fault.call_count == 2
    assert "ValueError: stop failed" in capsys.readouterr().out


def test_spin_returns_quietly_on_shutdown(capsys):
    executor = Mock()
    executor.spin_once.side_effect = RuntimeError("shutdown")
    sleep = Mock()
    on_fault = Mock()
    spin_forever(executor, lambda: not executor.spin_once.called, InvalidHandle, on_fault, sleep)
    on_fault.assert_not_called()
    executor.spin_once.assert_called_once_with(timeout_sec=0.1)
    sleep.assert_not_called()
    assert capsys.readouterr().out == ""


def test_spin_logs_type_changes_and_every_hundredth_error():
    errors = [RuntimeError(f"failure {i}") for i in range(1, 251)]
    errors[0] = InvalidHandle("gone")
    errors[5] = InvalidHandle("gone again")
    with patch("builtins.print") as log:
        run_spins(errors[:50] + [None] + errors[50:], Mock())
    expected = (1, 2, 6, 7, 100, 200)
    assert log.call_count == len(expected)
    for entry, count in zip(log.call_args_list, expected):
        message = entry.args[0]
        assert message.startswith(f"[bundle] spin_once error #{count}:")
        assert "Traceback (most recent call last)" in message
        exc = errors[count - 1]
        assert message.rstrip().endswith(f"{type(exc).__name__}: {exc}")
        assert entry.kwargs["flush"] is True


@pytest.mark.parametrize("error", [KeyboardInterrupt, SystemExit])
def test_spin_propagates_base_exceptions(error):
    executor = Mock()
    executor.spin_once.side_effect = error
    with pytest.raises(error):
        spin_forever(executor, lambda: not executor.spin_once.called, InvalidHandle, Mock())


def test_bundle_keeps_the_servo_and_wraps_it_for_dispatch():
    bundle_cls = load_main()["Go2DeviceBundle"]
    assert bundle_cls({}, "go2", Mock(), Mock()).loco_servo is None
    cfg = {"plugins": {"loco": {"enabled": True}, "loco_servo": {"enabled": True}}}
    with patch.dict(sys.modules, {"device": Mock(), "loco_servo": loco_servo}):
        bundle = bundle_cls(cfg, "go2", Mock(), Mock())
    adapter = bundle._plugins[-1]
    assert isinstance(adapter, ConfigErrorAdapter)
    assert isinstance(bundle.loco_servo, loco_servo.LocoServoPlugin)
    assert bundle.loco_servo is adapter._plugin


def test_main_passes_invalid_handle_and_forwards_faults_when_servo_is_loaded():
    ros, bundle, threads, spin = Mock(), Mock(), Mock(), Mock()
    ros.exceptions.InvalidHandle = InvalidHandle
    ns = load_main()
    ns.update(sys=Mock(argv=["main.py"]), _load_config=lambda: {}, _resolve_namespace=lambda cfg: "go2",
              ChannelFactoryInitialize=Mock(), RpcProxy=Mock(), rclpy=ros, threading=threads,
              Go2DeviceBundle=Mock(return_value=bundle), _spin_forever=spin,
              _start_registration=Mock(), ThreadingHTTPServer=Mock(), make_handler=Mock(), signal=Mock())
    with patch.dict(sys.modules, {"netifaces": None}):
        ns["main"]()
    threads.Thread.return_value.start.assert_called_once_with()
    threads.Thread.call_args.kwargs["target"]()
    executor, ok, recoverable, on_fault = spin.call_args.args
    assert executor is ros.executors.MultiThreadedExecutor.return_value
    assert ok is ros.ok and recoverable is InvalidHandle
    on_fault("spin failed")
    bundle.loco_servo.receive_fault.assert_called_once_with("spin failed")
    bundle.loco_servo = None
    on_fault("no servo")


def test_close_cancels_ticker_before_removing_and_destroying_node():
    ros = Mock()
    c = card()
    c._executor = ros.executor
    loco_servo.LocoServoPlugin._close(c, ros.node, ros.ticker)
    assert ros.mock_calls == [call.ticker.cancel(), call.executor.remove_node(ros.node),
                              call.node.destroy_node()]
    ros.node.destroy_timer.assert_not_called()
