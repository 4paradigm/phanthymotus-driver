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
    plugin._nav_submit_lock = threading.Lock()
    plugin._lock = threading.Lock()
    plugin._nav_arrived = threading.Event()
    plugin._nav_action_id = None
    if action == "resume_nav":
        plugin._nav_action_id = "active"
        plugin._nav_watch = spatial._NavWatch("active", "A", 5., {"x": 4., "y": 2.})
        plugin._nav_error = None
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
    plugin._nav_submit_lock = threading.Lock()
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
    plugin._nav_submit_lock = threading.Lock()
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
    plugin._nav_submit_lock = threading.Lock()
    plugin._nav_action_id = "active"
    plugin._nav_target_pose = {"x": 4., "y": 2.}
    plugin._nav_watch = spatial._NavWatch("active", "A", 5., plugin._nav_target_pose)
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


@pytest.fixture
def isolated_nav(spatial, active_nav):
    """Keep the real proxy and child dispatch, replacing just the two queues."""
    plugin = active_nav
    plugin._smart_motion = plugin._nav_error = None
    plugin._nav_arrived.clear()
    plugin._current_pose = dict(plugin._nav_target_pose)
    plugin._pose_ts = spatial.time.monotonic()
    plugin._client.PauseNav.return_value = plugin._client.ResumeNav.return_value = (0, "")
    plugin._client.NavigateTo.return_value = (0, "")

    proxy = spatial.ControlledSpatialIsolatedProxy.__new__(spatial.ControlledSpatialIsolatedProxy)
    proxy._proc = SimpleNamespace(is_alive=lambda: True)
    proxy._ipc_lock, proxy._request_id = threading.Lock(), 0
    proxy._nav_blocked = threading.Event()
    proxy._result_queue = Queue()

    def send(cmd):
        result = plugin.dispatch(cmd["action"], cmd["args"])
        proxy._result_queue.put({"id": cmd["id"], "result": result})

    proxy._command_queue = SimpleNamespace(put=send)
    return proxy, plugin


@pytest.mark.parametrize("terminal", ["obstacle", "arrival", "stop", "idle"])
def test_isolated_resume_requires_a_live_target(spatial, isolated_nav, terminal):
    proxy, plugin = isolated_nav
    if terminal == "idle":
        plugin._nav_watch = plugin._nav_action_id = plugin._nav_target_pose = None
    elif terminal == "stop":
        assert proxy.dispatch("stop_nav", {})["status"] == "stopped"
    else:
        data = ('{"type":"ctrl_info","data":{"obsInfo":{"state":true,"time":11}}}'
                if terminal == "obstacle" else '{"type":"ctrl_info","data":{"is_arrived":true}}')
        plugin._on_slam_info(SimpleNamespace(data=data))
        plugin._acp_wait_nav("active", "A", 5., watch=plugin._nav_watch)
    assert plugin._nav_watch is None and plugin._nav_action_id is None

    rejected = proxy.dispatch("resume_nav", {})
    plugin._client.ResumeNav.assert_not_called()
    assert rejected["dispatched"] is False and "error" in rejected
    assert not proxy.navigation_blocked
    if terminal == "obstacle":
        # The pose is at the goal, but ACP and a later synchronous waiter
        # must still report the same terminal obstacle failure.
        assert plugin._arrived_at(plugin._nav_target_pose) == 0.
        assert proxy.dispatch("wait_navigation_done", {}) == {
            "status": "error", "error": "blocked by obstacle for >10s"}
        assert spatial._acp_notify.call_args.args[:2] == ("active", "error")
    assert proxy.dispatch("stop_nav", {}) == {"status": "stopped"}
    assert spatial._acp_notify.call_count == (0 if terminal == "idle" else 1)
    assert proxy.dispatch("resume_nav", {})["dispatched"] is False
    plugin._client.ResumeNav.assert_not_called()

    accepted = proxy.dispatch("navigate_to_pose", {"x": 8.})
    watch = plugin._nav_watch
    assert watch.action_id == accepted["action_id"] != "active"
    assert plugin._nav_error is None and not plugin._nav_arrived.is_set()
    assert proxy.dispatch("pause_nav", {}) == {"status": "paused"}
    assert proxy.dispatch("resume_nav", {}) == {"status": "resumed"}
    assert plugin._nav_watch is watch and plugin._nav_action_id == watch.action_id
    plugin._client.ResumeNav.assert_called_once_with()


@pytest.mark.parametrize("race", ["arrival", "obstacle", "owner_changed"])
def test_pending_completion_cannot_be_resumed(isolated_nav, race):
    proxy, plugin = isolated_nav
    if race == "owner_changed":
        plugin._nav_action_id = "other"
    else:
        plugin._nav_arrived.set()
        if race == "obstacle":
            plugin._nav_error = "blocked"
    assert proxy.dispatch("resume_nav", {})["dispatched"] is False
    plugin._client.ResumeNav.assert_not_called()
    assert not proxy.navigation_blocked


def test_isolated_watch_cannot_retire_mid_resume(spatial, isolated_nav):
    proxy, plugin = isolated_nav
    watch = plugin._nav_watch
    gate = plugin._nav_submit_lock
    retiring = threading.Event()
    observed = []

    class ObservedGate:
        def __enter__(self):
            if gate.locked():
                retiring.set()
            gate.acquire()

        def __exit__(self, *exc):
            gate.release()

    plugin._nav_submit_lock = ObservedGate()
    spatial._acp_notify.side_effect = lambda *args: retiring.set()
    waiter = threading.Thread(target=plugin._acp_wait_nav, args=("active", "A", 5.),
                              kwargs={"watch": watch})

    def resume():
        plugin._nav_arrived.set()
        waiter.start()
        observed.append((retiring.wait(2.), plugin._nav_watch is watch,
                         plugin._lock.locked(), spatial._acp_notify.call_count))
        return 0, ""

    plugin._client.ResumeNav.side_effect = resume
    assert proxy.dispatch("resume_nav", {}) == {"status": "resumed"}
    waiter.join(2.)
    assert not waiter.is_alive()
    assert observed == [(True, True, False, 0)]
    assert plugin._nav_watch is None
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == ("active", "completed")


@pytest.mark.parametrize("contradiction", [{"dispatched": 0}, {"status": "resumed"}, {"code": None}])
def test_ambiguous_resume_refusal_remains_blocked(isolated_nav, contradiction):
    proxy, plugin = isolated_nav
    plugin.dispatch = Mock(return_value={"error": "failed", "code": "NO_ACTIVE_NAVIGATION",
                                         "dispatched": False, **contradiction})
    assert proxy.dispatch("resume_nav", {})["status"] == "nav_unconfirmed"
    assert proxy.navigation_blocked


def test_isolated_resume_rpc_timeout_still_blocks_until_fresh_stop(isolated_nav):
    proxy, plugin = isolated_nav
    plugin._client.ResumeNav.side_effect = TimeoutError("lost after dispatch")
    assert proxy.dispatch("resume_nav", {})["status"] == "nav_unconfirmed"
    assert proxy.navigation_blocked
    assert proxy.dispatch("resume_nav", {})["status"] == "nav_unconfirmed"
    plugin._client.ResumeNav.assert_called_once_with()
    assert proxy.dispatch("stop_nav", {}) == {"status": "stopped"}
    assert not proxy.navigation_blocked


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


@pytest.mark.parametrize("reply", [(3104, None), (False, None), None, TimeoutError("lost")])
@pytest.mark.parametrize("has_previous", [True, False])
def test_isolated_dispatch_latches_until_a_fresh_confirmed_stop(spatial, active_nav, reply, has_previous):
    plugin = active_nav
    plugin._smart_motion = None
    if not has_previous:
        plugin._nav_action_id = plugin._nav_watch = plugin._nav_target_pose = None
    watch = plugin._nav_watch
    client = plugin._client
    client.NavigateTo.side_effect = [reply, (0, "C")]
    client.PauseNav.side_effect = [(False, ""), TimeoutError("lost"), (0, "fresh")]
    plugin._get_pose = Mock(return_value=None)
    result = plugin.dispatch("navigate_to_pose", {"x": 5})
    assert result["status"] == "nav_unconfirmed" and result["base_available"] is False
    assert "stop_nav" in result["error"]
    for action in ("pause_nav", "resume_nav", "navigate_to_pose", "navigate_to_tag", "wait_navigation_done"):
        denied = plugin.dispatch(action, {"tag_name": "desk"})
        assert denied["status"] == "nav_unconfirmed" and denied["terminal"] is False
    for _ in range(2):
        assert "PauseNav" in plugin.dispatch("stop_nav", {})["error"]
        if has_previous:
            plugin._acp_wait_nav("active", "A", 5., watch=watch)
        assert plugin._nav_watch is watch
        assert plugin.dispatch("resume_nav", {})["status"] == "nav_unconfirmed"
    client.NavigateTo.assert_called_once()
    client.ResumeNav.assert_not_called()
    spatial._acp_notify.assert_not_called()
    spatial.threading.Thread.assert_not_called()
    assert plugin.dispatch("stop_nav", {}) == {"status": "stopped"}
    assert client.PauseNav.call_count == 3
    assert plugin._nav_watch is None and plugin._nav_action_id is None
    assert plugin.dispatch("navigate_to_pose", {"x": 6})["status"] == "navigating"
    spatial.threading.Thread.assert_called_once()
    if has_previous:
        plugin._acp_wait_nav("active", "A", 5., watch=watch)
        spatial._acp_notify.assert_called_once()
        assert spatial._acp_notify.call_args.args[:2] == ("active", "cancelled")
    else:
        spatial._acp_notify.assert_not_called()


def test_isolated_late_arrival_during_rpc_keeps_old_watch(spatial, active_nav):
    plugin = active_nav
    plugin._smart_motion = None
    plugin._get_pose = Mock(return_value=None)
    watch = plugin._nav_watch

    observed = []

    def dispatch_lost(*args, **kwargs):
        observed.append(plugin._lock.locked())
        plugin._acp_wait_nav("active", "A", 5., watch=watch)
        return 3104, None

    plugin._client.NavigateTo.side_effect = dispatch_lost
    assert "error" in plugin.dispatch("navigate_to_pose", {"x": 5})
    assert observed == [False] and plugin._nav_watch is watch
    spatial._acp_notify.assert_not_called()


def test_isolated_stop_retires_accepted_watch_even_if_caller_lost_ack(spatial, active_nav):
    plugin = active_nav
    plugin._smart_motion = None
    watch = plugin._nav_watch
    plugin._client.PauseNav.side_effect = [(3104, None), (0, ""), (0, "")]
    assert "error" in plugin.dispatch("stop_nav", {})
    assert plugin._nav_watch is watch
    spatial._acp_notify.assert_not_called()
    for _ in range(2):
        assert plugin.dispatch("stop_nav", {}) == {"status": "stopped"}
    plugin._acp_wait_nav("active", "A", 5., watch=watch)
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == ("active", "cancelled")


def test_uncertain_handoff_retains_previous_watch_until_confirmed_stop(spatial, active_nav):
    plugin = active_nav
    watch = plugin._nav_watch
    smart = plugin._smart_motion
    uncertain = {"status": "nav_unconfirmed", "terminal": False, "error": "Confirm stop_nav"}
    smart.navigate_to.return_value = uncertain
    smart.wait_nav_done.side_effect = [uncertain, {"status": "paused"}]
    smart.stop_nav.side_effect = [{"error": "PauseNav failed"}, {"status": "stopped"}, {"status": "stopped"}]
    assert plugin.dispatch("navigate_to_pose", {"x": 5}) == uncertain
    plugin._acp_wait_nav("active", "A", 5., watch=watch)
    assert "error" in plugin.dispatch("stop_nav", {})
    plugin._acp_wait_nav("active", "A", 5., watch=watch)
    assert plugin._nav_watch is watch and plugin._nav_action_id == "active"
    spatial._acp_notify.assert_not_called()
    spatial.threading.Thread.assert_not_called()
    assert plugin.dispatch("stop_nav", {})["status"] == "stopped"
    plugin._acp_wait_nav("active", "A", 5., watch=watch)
    assert plugin.dispatch("stop_nav", {})["status"] == "stopped"
    assert plugin._nav_watch is None and plugin._nav_action_id is None
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == ("active", "cancelled")
    smart.resume_nav.assert_not_called()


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
        waits = smart.wait_nav_done.call_args_list
        assert [(c.kwargs["action_id"], c.kwargs["wait_generation"]) for c in waits] == [
            (action_id, 0), (action_id, 1),
        ]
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
        observed.append((plugin._nav_submit_lock.locked(), plugin._lock.locked()))
        raise TimeoutError()

    plugin._client.PauseNav.side_effect = pause
    plugin._acp_wait_nav("active", "A", 5., watch=plugin._nav_watch)
    assert observed == [(True, False)]
    assert not plugin._nav_submit_lock.locked()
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


@pytest.fixture
def shared_spatial(active_nav, monkeypatch):
    # Exercise the bundle's real wiring branches with no SDK, executor or DDS.
    import ast
    import types
    folder = Path(__file__).resolve().parents[1]
    device = ast.parse((folder / "device.py").read_text(encoding="utf8"))
    device.body = [n for n in device.body if isinstance(n, ast.ClassDef) and n.name == 'SpatialPlugin']
    module = types.ModuleType("device")
    exec(compile(device, 'device.py', 'exec'), vars(module))
    legacy = module.SpatialPlugin.__new__(module.SpatialPlugin)
    legacy._node, legacy._db = Mock(), Mock()
    legacy._db.find_poi.return_value = {"x": 1., "y": 2.}
    legacy._smart_motion = active_nav._smart_motion
    module.SpatialPlugin = Mock(return_value=legacy)
    monkeypatch.setitem(sys.modules, 'device', module)
    controlled = types.ModuleType('controlled_spatial')
    controlled.ControlledSpatialPlugin = Mock(return_value=active_nav)
    controlled.ControlledSpatialIsolatedProxy = Mock()
    monkeypatch.setitem(sys.modules, 'controlled_spatial', controlled)
    source = (folder / 'main.py').read_text(encoding='utf8')
    start = source.index('        if plugins_cfg.get("slam",')
    end = source.index('        if plugins_cfg.get("controlled_spatial_map",', start)
    from textwrap import dedent
    def wire(isolated=False):
        bundle = SimpleNamespace(_plugins=[])
        config = {'slam': {'enabled': True}, 'controlled_spatial': {'enabled': True,
                  'isolated_process': isolated}}
        exec(dedent(source[start:end]), dict(self=bundle, plugins_cfg=config, namespace='g1',
             network_iface='lo', executor=None, slam_client=None, smart_motion=active_nav._smart_motion))
        assert len(bundle._plugins) == 2
        return bundle._plugins[0]
    return wire


@pytest.mark.parametrize("action", ["stop_nav", "resume_nav", "navigate_to_pose", "navigate_to_tag"])
def test_legacy_commands_preserve_paused_completion_owner(spatial, active_nav, shared_spatial, action):
    plugin = active_nav
    legacy = shared_spatial()
    smart = plugin._smart_motion
    plugin._nav_action_id = None
    smart.navigate_to.return_value = {"status": "navigating"}
    smart.wait_nav_done.side_effect = [{"status": "paused"}, {"status": "arrived"}]
    smart.resume_nav.return_value = {"status": "resumed"}
    smart.stop_nav.return_value = {"status": "stopped"}
    action_id = plugin.dispatch("navigate_to_pose", {"x": 5})["action_id"]
    def finish_wait():
        task = spatial.threading.Thread.call_args.kwargs
        task["target"](*task.get("args", ()))
    finish_wait()
    result = legacy.dispatch(action, {"x": 1, "tag_name": "desk"})
    if action.startswith("navigate_to"):
        assert "error" in result
        assert plugin._nav_action_id == action_id
        assert smart.navigate_to.call_count == 1
        spatial._acp_notify.assert_not_called()
        return
    if action == "resume_nav":
        assert result["status"] == "resumed"
        assert spatial.threading.Thread.call_count == 2
        finish_wait()
        waits = smart.wait_nav_done.call_args_list
        assert [(c.kwargs["action_id"], c.kwargs["wait_generation"]) for c in waits] == [
            (action_id, 0), (action_id, 1),
        ]
        expected = "completed"
    else:
        assert result["status"] == "stopped"
        expected = "cancelled"
    assert plugin._nav_action_id is None and plugin._nav_watch is None
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == (action_id, expected)


@pytest.mark.parametrize("isolated", [True, False])
def test_legacy_navigation_still_works_without_a_shared_action(active_nav, shared_spatial, isolated):
    legacy = shared_spatial(isolated)
    if not isolated:
        active_nav._nav_action_id = active_nav._nav_watch = None
    smart = active_nav._smart_motion
    smart.navigate_to.return_value = {"status": "navigating"}
    assert legacy.dispatch("navigate_to_pose", {"x": 1})["status"] == "navigating"
    smart.navigate_to.assert_called_once_with(1., 0., 0.)


@pytest.mark.parametrize('action,status', [('stop_nav', 'stopped'), ('resume_nav', 'resumed')])
def test_failed_peer_control_preserves_watch(spatial, active_nav, shared_spatial, action, status):
    legacy = shared_spatial()
    watch = active_nav._nav_watch
    reply = {'status': status, 'error': 'ack missing'}
    getattr(active_nav._smart_motion, action).return_value = reply
    assert legacy.dispatch(action, {}) == reply
    assert active_nav._nav_action_id == 'active' and active_nav._nav_watch is watch
    legacy._node.set_nav_target.assert_not_called()
    spatial._acp_notify.assert_not_called()
    spatial.threading.Thread.assert_not_called()


def test_peer_stop_during_wait_cancels_once(spatial, active_nav, shared_spatial):
    legacy = shared_spatial()
    smart = active_nav._smart_motion
    smart.stop_nav.return_value = {'status': 'stopped'}
    smart.pause_nav.return_value = {'status': 'paused'}
    def stop(**kwargs):
        assert legacy.dispatch('stop_nav', {})['status'] == 'stopped'
        return {'status': 'stopped'}
    smart.wait_nav_done.side_effect = stop
    assert legacy.dispatch('pause_nav', {})['status'] == 'paused'
    spatial._acp_notify.assert_not_called()
    active_nav._acp_wait_nav('active', 'A', 5., watch=active_nav._nav_watch)
    smart.stop_nav.assert_called_once_with()
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == ('active', 'cancelled')
    assert active_nav._nav_action_id is None and active_nav._nav_watch is None


def test_legacy_submission_cannot_overtake_accepted_goal(active_nav, shared_spatial):
    legacy = shared_spatial()
    smart = active_nav._smart_motion
    active_nav._nav_action_id = active_nav._nav_watch = None
    entered = threading.Event()
    release = threading.Event()
    def navigate(*args, **kwargs):
        entered.set()
        assert release.wait(3)
        return {'status': 'navigating'}
    smart.navigate_to.side_effect = navigate
    result = []
    sending = threading.Thread(target=lambda: result.append(active_nav.dispatch('navigate_to_pose', {'x': 5})))
    sending.start()
    try:
        assert entered.wait(2)
        assert active_nav._nav_submit_lock.locked() and not active_nav._lock.locked()
        assert 'error' in legacy.dispatch('navigate_to_pose', {'x': 1})
    finally:
        release.set()
        sending.join(3)
    assert not sending.is_alive() and result[0]['action_id'] == active_nav._nav_action_id
    assert smart.navigate_to.call_count == 1


def test_retired_wait_during_resume_ack_cannot_consume_current_action(spatial, active_nav):
    plugin = active_nav
    smart = plugin._smart_motion
    old = plugin._nav_watch
    smart.wait_nav_done.side_effect = [{"status": "wait_superseded"}, {"status": "arrived"}]
    def resume():
        # The worker advanced the generation. Its old wait reply is processed
        # before the host gets to install the new waiter.
        plugin._acp_wait_nav("active", "A", 5., watch=old)
        assert plugin._nav_watch is old
        spatial._acp_notify.assert_not_called()
        return {"status": "resumed"}
    smart.resume_nav.side_effect = resume
    assert plugin.dispatch("resume_nav", {})["status"] == "resumed"
    assert plugin._nav_watch.generation == 1
    spatial.threading.Thread.call_args.kwargs["target"]()
    spatial._acp_notify.assert_called_once()
    assert spatial._acp_notify.call_args.args[:2] == ("active", "completed")
