"""G1 isolated SLAM replies must belong to the current operation."""
from pathlib import Path
from queue import Empty, Queue
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.fixture
def spatial(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]))
    import controlled_spatial
    return controlled_spatial


@pytest.mark.parametrize("action,rpc,expected", [
    ("stop_nav", "PauseNav", "stopped"),
    ("pause_nav", "PauseNav", "paused"),
    ("resume_nav", "ResumeNav", "resumed"),
])
@pytest.mark.parametrize("code", [0, 3104, False, 0.0, None])
def test_only_integer_zero_confirms_nav_control(spatial, action, rpc, expected, code):
    plugin = spatial.ControlledSpatialPlugin.__new__(spatial.ControlledSpatialPlugin)
    plugin._smart_motion = None
    plugin._client = Mock()
    getattr(plugin._client, rpc).return_value = (code, "reply")
    result = plugin.dispatch(action, {})
    if type(code) is int and code == 0:
        assert result == {"status": expected}
    else:
        assert "status" not in result and rpc in result["error"]
    getattr(plugin._client, rpc).assert_called_once_with()


def test_late_success_does_not_confirm_later_stop(spatial):
    proxy = spatial._SlamRpcProxy.__new__(spatial._SlamRpcProxy)
    proxy._lock = threading.Lock()
    proxy._request_id = 0
    proxy._cmd_q = Queue()
    proxy._result_q = Queue()
    assert proxy._call("ResumeNav", timeout=0.001) == (3104, None)
    proxy._result_q.put({"id": 1, "code": 0, "resp": "late resume"})
    proxy._result_q.put({"id": 2, "code": 3102, "resp": "stop rejected"})
    assert proxy.PauseNav() == (3102, "stop rejected")
    assert [proxy._cmd_q.get_nowait()["id"] for _ in range(2)] == [1, 2]
    assert proxy._cmd_q.empty()


def test_rpc_worker_correlates_failure_and_success(spatial, monkeypatch):
    client = Mock()
    client.PauseNav.side_effect = [RuntimeError("lost"), (0, "ok")]
    monkeypatch.setitem(sys.modules, "unitree_sdk2py.core.channel",
                        SimpleNamespace(ChannelFactoryInitialize=Mock()))
    monkeypatch.setitem(sys.modules, "unitree_sdk2py.g1.slam.slam_client",
                        SimpleNamespace(SlamClient=lambda: client))
    monkeypatch.setattr(spatial, "time", SimpleNamespace(sleep=Mock()))
    req, resp = Queue(), Queue()
    for number, method in enumerate(["PauseNav", "Unknown", "PauseNav"], 41):
        req.put({"id": number, "method": method})
    req.put(None)
    spatial._slam_rpc_worker(req, resp, "lo")
    assert [resp.get_nowait() for _ in range(3)] == [
        {"id": 41, "code": -1, "resp": "lost"},
        {"id": 42, "code": -1, "resp": "unknown method: Unknown"},
        {"id": 43, "code": 0, "resp": "ok"},
    ]
    assert client.PauseNav.call_count == 2
    with pytest.raises(Empty):
        resp.get_nowait()


@pytest.mark.parametrize("action", ["navigate_to_pose", "navigate_to_tag"])
@pytest.mark.parametrize("accepted", [True, False])
def test_only_accepted_handoff_spawns_arrival_waiter(spatial, monkeypatch, action, accepted):
    plugin = spatial.ControlledSpatialPlugin.__new__(spatial.ControlledSpatialPlugin)
    plugin._smart_motion = Mock()
    plugin._smart_motion.navigate_to.return_value = ({"status": "navigating"} if accepted else
                                                     {"error": "PauseNav failed"})
    plugin._lock = threading.Lock()
    plugin._nav_action_id = None
    plugin._nav_watch = None
    plugin._nav_arrived = threading.Event()
    plugin._active_map = "lab"
    plugin._db = Mock()
    plugin._db.find_poi.return_value = {"x": 1, "y": 2}
    thread = Mock()
    monkeypatch.setattr(spatial, "threading", SimpleNamespace(Thread=thread))
    result = plugin.dispatch(action, {"tag_name": "desk", "x": 1, "y": 2})
    if accepted:
        assert result["status"] == "navigating" and result["action_id"]
        thread.return_value.start.assert_called_once_with()
    else:
        assert result == {"error": "PauseNav failed"}
        thread.assert_not_called()


@pytest.mark.parametrize("code", [0, None, 3102])
def test_stall_does_not_claim_cancellation(spatial, monkeypatch, code):
    plugin = spatial.ControlledSpatialPlugin.__new__(spatial.ControlledSpatialPlugin)
    plugin._nav_arrived = threading.Event()
    plugin._smart_motion = plugin._nav_target_pose = None
    plugin._nav_error = None
    plugin._lock = threading.Lock()
    plugin._fallback_nav_lock = threading.Lock()
    plugin._get_pose = Mock(return_value=None)
    plugin._arrived_at = Mock(return_value=None)
    plugin._client = Mock()
    plugin._client.PauseNav.return_value = (code, None)
    monkeypatch.setattr(spatial, "time", SimpleNamespace(time=Mock(side_effect=[1., 5.]), sleep=Mock()))
    result = plugin.dispatch("wait_navigation_done", {"stall_timeout": 2})
    assert result["status"] == "timeout"
    assert "cancelled" not in result["error"]
    assert ("pause confirmed" if code == 0 else "PauseNav failed") in result["error"]
    plugin._client.PauseNav.assert_called_once_with()


@pytest.fixture
def active_nav(spatial, monkeypatch):
    plugin = spatial.ControlledSpatialPlugin.__new__(spatial.ControlledSpatialPlugin)
    plugin._lock = threading.Lock()
    plugin._fallback_nav_lock = threading.Lock()
    plugin._nav_action_id = "active"
    plugin._nav_target_pose = {"x": 4., "y": 2.}
    plugin._nav_watch = ("active", "A", 5., plugin._nav_target_pose)
    plugin._nav_arrived = threading.Event()
    plugin._nav_arrived.set()
    plugin._nav_error = "prior"
    plugin._active_map = "lab"
    plugin._db = Mock()
    plugin._db.find_poi.return_value = {"x": 1., "y": 3.}
    plugin._client = Mock()
    plugin._smart_motion = Mock()
    monkeypatch.setattr(spatial, "_acp_notify", Mock())
    monkeypatch.setattr(spatial, "threading", SimpleNamespace(Thread=Mock()))
    return plugin


@pytest.mark.parametrize("smart", [True, False])
@pytest.mark.parametrize("action", ["navigate_to_tag", "navigate_to_pose"])
def test_rejection_retains_prior_target_and_completion(spatial, active_nav, smart, action):
    plugin = active_nav
    if smart:
        plugin._smart_motion.navigate_to.return_value = {"error": "Navigation wait busy"}
    else:
        plugin._smart_motion = None
        plugin._client.NavigateTo.return_value = (3104, None)
    result = plugin.dispatch(action, {"tag_name": "desk", "x": 1, "y": 3})
    assert "error" in result
    assert plugin._nav_action_id == "active"
    assert plugin._nav_target_pose == {"x": 4., "y": 2.}
    assert plugin._nav_arrived.is_set() and plugin._nav_error == "prior"
    spatial._acp_notify.assert_not_called()
    spatial.threading.Thread.assert_not_called()


@pytest.mark.parametrize("action", ["stop_nav", "resume_nav"])
def test_paused_target_has_one_final_notification(spatial, active_nav, action):
    plugin = active_nav
    plugin._nav_action_id = None
    smart = plugin._smart_motion
    smart.navigate_to.return_value = {"status": "navigating"}
    smart.wait_nav_done.side_effect = [{"status": "paused"}, {"status": "arrived"}]
    smart.resume_nav.side_effect = [{"error": "ResumeNav failed"}, {"status": "resumed"}]
    smart.stop_nav.return_value = {"status": "stopped"}
    action_id = plugin.dispatch("navigate_to_pose", {"x": 5})["action_id"]
    assert smart.navigate_to.call_args.kwargs["action_id"] == action_id
    def finish_wait():
        task = spatial.threading.Thread.call_args.kwargs
        task["target"](*task.get("args", ()))
    finish_wait()
    assert plugin._nav_action_id == action_id
    spatial._acp_notify.assert_not_called()
    assert "error" in plugin.dispatch("resume_nav", {})
    assert spatial.threading.Thread.call_count == 1
    if action == "resume_nav":
        assert plugin.dispatch(action, {})["status"] == "resumed"
        assert spatial.threading.Thread.call_count == 2
        finish_wait()
        expected = "completed"
    else:
        assert plugin.dispatch(action, {})["status"] == "stopped"
        expected = "cancelled"
    assert plugin._nav_action_id is None
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == (action_id, expected)


@pytest.mark.parametrize("route", ["arrival", "error", "pose", "stall", "timeout"])
def test_fallback_retires_watcher_and_id_together(spatial, active_nav, monkeypatch, route):
    plugin = active_nav
    plugin._smart_motion = None
    plugin._client.PauseNav.return_value = (3102, "lost")
    plugin._nav_error = "blocked" if route == "error" else None
    plugin._get_pose = Mock(return_value=None)
    plugin._arrived_at = Mock(return_value=0.1 if route == "pose" else None)
    plugin._nav_arrived = Mock()
    plugin._nav_arrived.wait.return_value = route in ("arrival", "error")
    clock = iter([0., 0.])
    monkeypatch.setattr(spatial, "time", SimpleNamespace(time=lambda: next(clock, 181.)))
    watch = plugin._nav_watch
    plugin._acp_wait_nav("active", "A", 200 if route == "timeout" else 5, watch=watch)
    assert plugin._nav_action_id is None and plugin._nav_watch is None
    spatial._acp_notify.assert_called_once()
    action_id, status, report = spatial._acp_notify.call_args.args
    assert action_id == "active"
    assert status == ("completed" if route in ("arrival", "pose") else "error")
    if route == "stall":
        plugin._client.PauseNav.assert_called_once()
        assert "PauseNav failed" in report["error"]
    else:
        plugin._client.PauseNav.assert_not_called()


@pytest.mark.parametrize("first", ["acp", "sync"])
def test_obstacle_during_pose_check_remains_visible_to_both_waiters(spatial, active_nav, first):
    plugin = active_nav
    plugin._nav_error = plugin._smart_motion = None
    plugin._get_pose = Mock(return_value=None)
    plugin._nav_arrived = Mock(wraps=threading.Event())
    plugin._nav_arrived.wait.return_value = False
    watch = plugin._nav_watch

    def arrive(_):
        plugin._on_slam_info(SimpleNamespace(
            data='{"type":"ctrl_info","data":{"obsInfo":{"state":true,"time":11}}}'))
        return .05

    plugin._arrived_at = arrive
    if first == "sync":
        assert plugin.dispatch("wait_navigation_done", {})["status"] == "error"
    plugin._acp_wait_nav("active", "A", 5., watch=watch)
    latest = plugin.dispatch("wait_navigation_done", {})
    assert latest == {"status": "error", "error": "blocked by obstacle for >10s"}
    spatial._acp_notify.assert_called_once()
    action_id, status, report = spatial._acp_notify.call_args.args
    assert (action_id, status, report["error"]) == ("active", "error", latest["error"])
    plugin._client.NavigateTo.return_value = (0, "")
    plugin.dispatch("navigate_to_pose", {"x": 2})
    assert plugin._nav_error is None and not plugin._nav_arrived.is_set()


def test_old_sync_waiter_cannot_pause_new_target(spatial, active_nav, monkeypatch):
    plugin = active_nav
    plugin._smart_motion = plugin._nav_error = None
    plugin._nav_arrived.clear()
    plugin._client.NavigateTo.return_value = (0, "")
    plugin._client.PauseNav.return_value = (0, "")
    plugin._arrived_at = plugin._get_pose = Mock(return_value=None)
    times = iter([0., 10.])
    clock = SimpleNamespace(time=lambda: next(times, 10.),
                            sleep=lambda _: plugin.dispatch("navigate_to_pose", {"x": 3}))
    monkeypatch.setattr(spatial, "time", clock)
    result = plugin.dispatch("wait_navigation_done", {"stall_timeout": 2})
    plugin._client.PauseNav.assert_not_called()
    assert result["status"] == "error" and "superseded" in result["error"]


def test_old_fallback_stall_cannot_pause_replacement(spatial, active_nav, monkeypatch):
    plugin = active_nav
    plugin._smart_motion = None
    plugin._client.NavigateTo.return_value = (0, "")
    plugin._client.PauseNav.return_value = (0, "")
    plugin._get_pose = Mock(return_value=None)
    plugin._arrived_at = Mock(return_value=None)
    plugin._nav_arrived = Mock()
    new = {}

    def replace(**kwargs):
        new.update(plugin.dispatch("navigate_to_pose", {"x": 5, "y": 3}))
        return False

    plugin._nav_arrived.wait.side_effect = replace
    clock = iter([0., 0.])
    monkeypatch.setattr(spatial, "time", SimpleNamespace(time=lambda: next(clock, 10.)))
    plugin._acp_wait_nav("active", "A", 5., watch=plugin._nav_watch)
    assert plugin._nav_action_id == new["action_id"] == plugin._nav_watch.action_id
    plugin._client.PauseNav.assert_not_called()
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == ("active", "cancelled")


def test_fallback_stall_reports_failed_pause_without_holding_pose_lock(spatial, active_nav, monkeypatch):
    plugin = active_nav
    plugin._smart_motion = None
    plugin._get_pose = Mock(return_value=None)
    plugin._arrived_at = Mock(return_value=None)
    plugin._nav_arrived = Mock()
    plugin._nav_arrived.wait.return_value = False
    clock = iter([0., 0.])
    monkeypatch.setattr(spatial, "time", SimpleNamespace(time=lambda: next(clock, 10.)))
    observed = []

    def pause():
        observed.append((plugin._fallback_nav_lock.locked(), plugin._lock.locked()))
        raise TimeoutError()

    plugin._client.PauseNav.side_effect = pause
    plugin._acp_wait_nav("active", "A", 5., watch=plugin._nav_watch)
    assert observed == [(True, False)]
    assert not plugin._fallback_nav_lock.locked()
    assert plugin._nav_action_id is None and plugin._nav_watch is None
    spatial._acp_notify.assert_called_once()
    action_id, status, report = spatial._acp_notify.call_args.args
    assert (action_id, status) == ("active", "error")
    assert "PauseNav failed (TimeoutError)" in report["error"]


def test_new_arrival_cannot_overtake_previous_cancellation(spatial, active_nav):
    smart = active_nav._smart_motion
    smart.navigate_to.return_value = {"status": "navigating"}
    smart.wait_nav_done.return_value = {"status": "arrived"}
    # A replacement can finish immediately, even before Thread.start returns.
    thread = spatial.threading.Thread
    thread.return_value.start.side_effect = lambda: thread.call_args.kwargs["target"]()
    reply = active_nav.dispatch("navigate_to_pose", {"x": 7})
    assert [c.args[:2] for c in spatial._acp_notify.call_args_list] == [
        ("active", "cancelled"), (reply["action_id"], "completed"),
    ]


def test_late_paused_waiter_cannot_clear_resumed_action(spatial, active_nav):
    plugin, smart = active_nav, active_nav._smart_motion
    plugin._nav_action_id = None
    smart.navigate_to.return_value = {"status": "navigating"}
    smart.resume_nav.return_value = {"status": "resumed"}
    action_id = plugin.dispatch("navigate_to_pose", {"x": 7})["action_id"]

    def pause_then_resume(**kwargs):
        assert plugin.dispatch("resume_nav", {})["status"] == "resumed"
        return {"status": "paused"}

    smart.wait_nav_done.side_effect = pause_then_resume
    spatial.threading.Thread.call_args.kwargs["target"]()
    assert plugin._nav_action_id == action_id
    spatial._acp_notify.assert_not_called()
    smart.wait_nav_done.side_effect = [{"status": "arrived"}]
    spatial.threading.Thread.call_args.kwargs["target"]()
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == (action_id, "completed")
