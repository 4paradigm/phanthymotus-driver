"""Go2 bundle spin and timer teardown without ROS or the Unitree SDK."""

import ast
import time
import traceback
from unittest.mock import Mock, call, patch

import pytest

from go2_loco_servo_fakes import BUNDLE, card, loco_servo


def load_spin_forever():
    tree = ast.parse((BUNDLE / "main.py").read_text(encoding="utf-8"))
    body = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "_spin_forever"]
    ns = {"time": time, "traceback": traceback}
    exec(compile(ast.Module(body=body, type_ignores=[]), "main.py", "exec"), ns)
    return ns["_spin_forever"]


spin_forever = load_spin_forever()


def test_spin_continues_after_callback_error():
    executor = Mock()
    executor.spin_once.side_effect = [None, RuntimeError("callback failed"), None]
    sleeps = []
    spin_forever(executor, lambda: executor.spin_once.call_count < 3, sleeps.append)
    assert executor.spin_once.call_args_list == [call(timeout_sec=0.1)] * 3
    assert sleeps == [0.05]


def test_spin_returns_quietly_on_shutdown(capsys):
    executor = Mock()
    executor.spin_once.side_effect = RuntimeError("shutdown")
    sleep = Mock()
    spin_forever(executor, lambda: not executor.spin_once.called, sleep)
    executor.spin_once.assert_called_once_with(timeout_sec=0.1)
    sleep.assert_not_called()
    assert capsys.readouterr().out == ""


def test_spin_logs_first_and_every_hundredth_error_and_sleeps_after_each():
    executor = Mock()
    executor.spin_once.side_effect = [RuntimeError(f"failure {i}") for i in range(1, 251)] + [None]
    sleeps = []
    with patch("builtins.print") as log:
        spin_forever(executor, lambda: executor.spin_once.call_count < 251, sleeps.append)
    assert sleeps == [0.05] * 250
    assert log.call_count == 3
    for entry, count in zip(log.call_args_list, (1, 100, 200)):
        message = entry.args[0]
        assert message.startswith(f"[bundle] spin_once error #{count}:")
        assert "Traceback (most recent call last)" in message
        assert message.rstrip().endswith(f"RuntimeError: failure {count}")
        assert entry.kwargs["flush"] is True


@pytest.mark.parametrize("error", [KeyboardInterrupt, SystemExit])
def test_spin_propagates_base_exceptions(error):
    executor = Mock()
    executor.spin_once.side_effect = error
    with pytest.raises(error):
        spin_forever(executor, lambda: not executor.spin_once.called)


def test_close_cancels_ticker_before_removing_and_destroying_node():
    ros = Mock()
    c = card()
    c._executor = ros.executor
    loco_servo.LocoServoPlugin._close(c, ros.node, ros.ticker)
    assert ros.mock_calls == [call.ticker.cancel(), call.executor.remove_node(ros.node),
                              call.node.destroy_node()]
    ros.node.destroy_timer.assert_not_called()
