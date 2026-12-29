"""Go2 bundle spin and timer teardown without ROS or the Unitree SDK."""

from __future__ import annotations

import ast
from collections import Counter
import sys
import time
import traceback
from types import ModuleType
from unittest.mock import Mock, call, patch

import pytest
import yaml

from go2_loco_servo_fakes import (AGILE, BUNDLE, FakeProxy, card, loco_servo, send,
                                  started, walk_then_lock)
from common.config_errors import ConfigErrorAdapter


class InvalidHandle(Exception):
    pass


def load_main():
    tree = ast.parse((BUNDLE / "main.py").read_text(encoding="utf-8"))
    body = [n for n in tree.body
            if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in (
                "_spin_forever", "Go2DeviceBundle", "main")
            or isinstance(n, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == "_SPIN_ERROR_TIMEOUT_S" for t in n.targets)]
    ns = {"time": time, "traceback": traceback}
    exec(compile(ast.Module(body=body, type_ignores=[]), "main.py", "exec"), ns)
    return ns


spin_forever = load_main()["_spin_forever"]


def run_spins(outcomes, on_fault, recoverable=InvalidHandle, spin_dt=0.0):
    # End on a success so ok() stays true while handling the last error.
    now_ms = 0
    spin_ms = round(spin_dt * 1000)
    executor = Mock()
    sleeps = []

    def spin_once(timeout_sec=0.1):
        nonlocal now_ms
        idx = executor.spin_once.call_count - 1
        outcome = outcomes[idx] if idx < len(outcomes) else None
        now_ms += spin_ms
        if outcome is not None:
            raise outcome

    def fake_sleep(dt):
        nonlocal now_ms
        sleeps.append(dt)
        now_ms += round(dt * 1000)

    executor.spin_once.side_effect = spin_once
    spin_forever(executor, lambda: executor.spin_once.call_count <= len(outcomes),
                 recoverable, on_fault, fake_sleep, lambda: now_ms / 1000.0)
    assert executor.spin_once.call_args_list == [call(timeout_sec=0.1)] * (len(outcomes) + 1)
    assert sleeps == [0.05] * sum(outcome is not None for outcome in outcomes)


def test_spin_skips_one_destroyed_handle(capsys):
    on_fault = Mock()
    run_spins([InvalidHandle("node destroyed")], on_fault)
    on_fault.assert_not_called()
    assert "InvalidHandle: node destroyed" in capsys.readouterr().out


def test_success_resets_the_consecutive_error_window():
    on_fault = Mock()
    errors = [InvalidHandle("stale") for _ in range(10)]
    run_spins(errors + [None] + errors, on_fault, recoverable=(ValueError, InvalidHandle))
    on_fault.assert_not_called()


def test_spin_reports_after_the_watchdog_window_for_fast_errors():
    on_fault = Mock()
    run_spins([InvalidHandle(f"stale {i}") for i in range(1, 14)], on_fault)
    assert on_fault.call_args_list == [
        call(f"ROS 收消息线程异常：InvalidHandle: stale {i}", True) for i in (11, 12, 13)]


def test_slow_spin_errors_bound_the_stop_delay_by_elapsed_time():
    on_fault = Mock()
    run_spins([InvalidHandle(f"stale {i}") for i in range(1, 7)], on_fault, spin_dt=0.1)
    assert on_fault.call_args_list == [
        call(f"ROS 收消息线程异常：InvalidHandle: stale {i}", True) for i in (5, 6)]


def test_spin_continues_after_callback_error():
    on_fault = Mock()
    run_spins([None, RuntimeError("callback failed")], on_fault)
    on_fault.assert_called_once_with("ROS 收消息线程异常：RuntimeError: callback failed", False)


def test_one_foreign_error_is_visible_until_a_successful_restart():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    assert c.dispatch("info", {})["receive_error"] is None
    run_spins([RuntimeError("camera failed")], c.receive_fault)
    info = c.dispatch("info", {})
    reason = "ROS 收消息线程异常：RuntimeError: camera failed"
    assert info["state"] == "running" and info["receive_error"] == reason
    send(c, [0.3, 0, 0, 0, 0, 0])
    assert len(proxy.moves) == 1 and proxy.stops == 0
    c.dispatch("stop", {})
    assert c.dispatch("start", {})["state"] == "error"
    assert c.dispatch("info", {})["receive_error"] == reason
    assert c.dispatch("start", {"input_topic": "/t"})["state"] == "ready"
    assert c.dispatch("info", {})["receive_error"] is None


def test_sustained_errors_disarm_and_the_next_retries_the_stop():
    proxy = FakeProxy()
    proxy.StopMove = Mock(side_effect=[3104, 0])
    c = started(proxy=proxy)
    run_spins([RuntimeError(f"failure {i}") for i in range(1, 13)], c.receive_fault)
    info = c.dispatch("info", {})
    assert info["state"] == "error" and "failure 11" in info["message"]
    assert info["receive_error"].endswith("failure 12")
    assert proxy.StopMove.call_count == 2 and not info["stop_pending"]


@pytest.mark.parametrize("pending", [False, True])
def test_broken_spin_services_an_ended_stream_without_disarming_it(pending):
    c, proxy, state = walk_then_lock()
    c.dispatch("stop", {})
    state.code = AGILE
    if pending:
        proxy.stop_ret = 3104
        c._tick()
        assert c.dispatch("info", {})["stop_pending"]
        proxy.stop_ret = 0
    stops = proxy.stops
    run_spins([RuntimeError("camera")], c.receive_fault)
    assert proxy.stops == stops and c.dispatch("info", {})["stop_deferred"]
    run_spins([InvalidHandle("gone") for _ in range(11)], c.receive_fault)
    info = c.dispatch("info", {})
    assert proxy.stops == stops + 1
    assert not info["stop_pending"] and not info["stop_deferred"]
    assert info["state"] == "idle" and "message" not in info
    assert info["receive_error"].endswith("InvalidHandle: gone")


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
    # Success resets the error counter and type latch, so the second burst restarts at #1.
    expected = (
        (1, errors[0]),
        (2, errors[1]),
        (6, errors[5]),
        (7, errors[6]),
        (1, errors[50]),
        (100, errors[149]),
        (200, errors[249]),
    )
    assert log.call_count == len(expected)
    for entry, (count, exc) in zip(log.call_args_list, expected):
        message = entry.args[0]
        assert message.startswith(f"[bundle] spin_once error #{count}:")
        assert "Traceback (most recent call last)" in message
        assert message.rstrip().endswith(f"{type(exc).__name__}: {exc}")
        assert entry.kwargs["flush"] is True


@pytest.mark.parametrize("error", [KeyboardInterrupt, SystemExit])
def test_spin_propagates_base_exceptions(error):
    executor = Mock()
    executor.spin_once.side_effect = error
    with pytest.raises(error):
        spin_forever(executor, lambda: not executor.spin_once.called, InvalidHandle, Mock())


def test_driver_yaml_cards_match_the_tools_actually_served():
    config = yaml.safe_load((BUNDLE / "config.yaml").read_text(encoding="utf-8"))
    cards = yaml.safe_load((BUNDLE / "driver.yaml").read_text(encoding="utf-8"))["cards"]
    stubs = {name: Mock() for name in (
        "rclpy", "rclpy.node", "rclpy.qos", "std_msgs.msg", "sensor_msgs.msg",
        "audio_msgs.msg", "cv2", "numpy", "pointcloud_utils", "body_mount", "camera_specs")}
    stubs["rclpy.node"].Node = object
    stubs["body_mount"].parse_config.return_value = None
    stubs["loco_servo"] = loco_servo

    def init_spatial(self, *args):
        self._pos_tag_topic = self._mapping_topic = self._slam_cloud_topic = self._grid_map_topic = ""

    with patch.dict(sys.modules, stubs):
        # Load fresh Go2 modules even if another bundle uses the same names.
        for name in ("device", "lidar", "spatial", "ext_devices", "vision_capture"):
            path = BUNDLE / f"{name}.py"
            module = sys.modules[name] = ModuleType(name)
            exec(compile(path.read_text(encoding="utf-8"), str(path), "exec"), vars(module))

        import device
        import ext_devices
        import lidar
        import spatial
        import vision_capture

        # Skip hardware, device discovery and SLAM startup. Keep the tool methods.
        for name in ("_MicNode", "_SpeakerNode", "_LocoStateNode", "_CameraNode", "_LowStateNode", "_AsrNode"):
            setattr(device, name, Mock())
        lidar._LidarNode = vision_capture.Node = Mock()
        ext_devices._enumerate_ext_mics = ext_devices._enumerate_ext_cameras = lambda: []
        spatial.SpatialPlugin.__init__ = init_spatial
        bundle = load_main()["Go2DeviceBundle"](config, "go2", Mock(), Mock())
        tools = bundle.get_all_tools()

    declared = Counter((c["name"], c["type"]) for c in cards)
    served = Counter((t["name"], t["type"]) for t in tools)
    assert declared == served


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
    on_fault("first", False)
    on_fault("spin failed", True)
    assert bundle.loco_servo.receive_fault.call_args_list == [call("first", False), call("spin failed", True)]
    bundle.loco_servo = None
    on_fault("no servo", True)


def test_close_cancels_ticker_before_removing_and_destroying_node():
    ros = Mock()
    c = card()
    c._executor = ros.executor
    loco_servo.LocoServoPlugin._close(c, ros.node, ros.ticker)
    assert ros.mock_calls == [call.ticker.cancel(), call.executor.remove_node(ros.node),
                              call.node.destroy_node()]
    ros.node.destroy_timer.assert_not_called()
