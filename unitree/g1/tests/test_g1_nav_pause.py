"""Exercise SmartMotion's real command loop with offline SDK, ROS and queue boundaries."""
import ast
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


def run_commands(monkeypatch, commands, *, pause=(0, ""), resume=(0, ""), stop=0, navigate=None,
                 emergency=None, before_command=None):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]))
    import safety_harness as safety
    from common import logsafe
    monkeypatch.setattr(logsafe, "install", Mock())  # Keep pytest's process-wide output capture.

    class Node:
        def __init__(self, name):
            pass

        def create_publisher(self, *args):
            return SimpleNamespace(publish=lambda msg: loco.events.append(json.loads(msg.data)))

        def create_subscription(self, *args):
            pass

    loco, slam = Mock(), Mock()
    loco.events = []
    loco.BeginStopMove.return_value = lambda: stop
    slam.NavigateTo.return_value = (0, "")
    slam.NavigateTo.side_effect = navigate
    slam.PauseNav.side_effect = [pause, (0, "shutdown")]
    slam.ResumeNav.side_effect = [resume]
    callbacks = {}

    def subscribe(topic, _):
        def init(callback, depth, *, latest_only=False):
            assert latest_only is (topic in ("rt/lowstate", "rt/odommodestate"))
            callbacks[topic] = callback
        return SimpleNamespace(Init=init)

    modules = {
        "rclpy": Mock(), "rclpy.node": SimpleNamespace(Node=Node),
        "rclpy.qos": Mock(), "rclpy.executors": Mock(),
        "std_msgs.msg": SimpleNamespace(String=SimpleNamespace, UInt8MultiArray=object),
        "unitree_sdk2py.core.channel": SimpleNamespace(ChannelFactoryInitialize=Mock(), ChannelSubscriber=subscribe),
        "unitree_sdk2py.g1.loco.g1_loco_client": SimpleNamespace(LocoClient=lambda: loco),
        "unitree_sdk2py.g1.slam.slam_client": SimpleNamespace(SlamClient=lambda: slam),
        "unitree_sdk2py.idl.unitree_hg.msg.dds_": Mock(),
        "unitree_sdk2py.idl.unitree_go.msg.dds_": Mock(),
        "unitree_sdk2py.idl.std_msgs.msg.dds_": Mock(),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    # Run a safety tick after each command, with a healthy link and clear path.
    clock = SimpleNamespace(now=1.)
    monkeypatch.setattr(safety, "time", SimpleNamespace(
        monotonic=lambda: clock.now, time=lambda: clock.now,
        sleep=lambda _: pytest.fail("paused navigation blocked the command loop")))
    script = iter(enumerate(commands + ["shutdown"]))
    replies = []

    def next_command(timeout):
        index, method = next(script)
        clock.now += .11
        if before_command:
            before_command(index, callbacks, loco, slam)
        if emergency == "tilt" and index == 1:
            callbacks["rt/lowstate"](SimpleNamespace(
                imu_state=SimpleNamespace(rpy=[1.5, 0., 0.]), motor_state=[]))
        kwargs = method if isinstance(method, dict) else {"method": method}
        return dict(_req_id=index, x=1., y=0., yaw=0., vx=.2, vy=0., vyaw=0., duration=0., **kwargs)

    safety._run_smart_motion_process(
        "offline", {"comm_timeout": .08 if emergency == "comm_timeout" else 2.}, "unused",
        SimpleNamespace(get=next_command), SimpleNamespace(put=replies.append))
    # An interrupt can complete before the wait it interrupted. Correlate by id.
    replies.sort(key=lambda reply: reply["_req_id"])
    assert [reply["_req_id"] for reply in replies] == list(range(len(commands) + 1))
    return replies, slam, loco


@pytest.mark.parametrize("pause", [(0, ""), (3104, "timeout")])
def test_stop_move_identifies_the_parked_action_without_completing_it(monkeypatch, pause):
    replies, slam, loco = run_commands(monkeypatch, [
        {"method": "navigate_to", "action_id": "g1_nav_task"},
        "wait_nav_done", {"method": "stop", "pause_navigation": True}, "get_state",
    ], pause=pause)
    events = [event for event in loco.events if event["type"] == "nav_paused"]
    if pause[0]:
        assert replies[2]["nav_pause"]["status"] == "unconfirmed" and not events
        return
    assert len(events) == 1 and events[0]["reason"] == "stop_move"
    for receipt in (events[0], replies[1], replies[2]["nav_pause"]):
        assert receipt["action_id"] == "g1_nav_task"
        assert receipt["status"] == "paused" and receipt["terminal"] is False
    assert replies[3]["navigation"]["action_id"] == "g1_nav_task"
    assert not replies[3]["base_available"]
    slam.ResumeNav.assert_not_called()


def test_stop_does_not_resume_a_manual_pause_on_clear_path(monkeypatch):
    replies, slam, loco = run_commands(
        monkeypatch, ["navigate_to", "pause_nav", "stop", "get_state"],
        pause=(0, ""), resume=(0, ""))
    assert replies[1]["status"] == "paused"
    assert replies[2]["ret"] == 0 and replies[3]["state"] == "nav_paused"
    assert not replies[3]["base_available"]
    slam.ResumeNav.assert_not_called()
    assert slam.PauseNav.call_count == 2  # User pause and separate shutdown.
    assert loco.BeginStopMove.call_count == 2  # stop, then shutdown cleanup.


def test_wait_on_paused_nav_keeps_command_loop_available_for_shutdown(monkeypatch):
    replies, slam, loco = run_commands(
        monkeypatch, ["navigate_to", "pause_nav", "wait_nav_done", "stop"],
        pause=(0, ""), resume=(0, ""))
    assert replies[2]["status"] == "paused" and replies[3]["ret"] == 0
    assert replies[4]["status"] == "shutdown"
    slam.ResumeNav.assert_not_called()
    assert loco.BeginStopMove.call_count == 2


@pytest.mark.parametrize("reply", [(0, ""), (7, ""), (False, ""), None, TimeoutError("nav timeout")])
@pytest.mark.parametrize("action", ["pause_nav", "resume_nav"])
def test_nav_state_changes_only_after_valid_ack(monkeypatch, reply, action):
    commands = ["navigate_to", "pause_nav"]
    if action == "resume_nav":
        commands.append("resume_nav")
    responses, slam, _ = run_commands(
        monkeypatch, commands + ["get_state"],
        pause=reply if action == "pause_nav" else (0, ""), resume=reply)
    confirmed = isinstance(reply, tuple) and type(reply[0]) is int and reply[0] == 0
    result = responses[len(commands) - 1]
    if confirmed:
        assert result["status"] == ("paused" if action == "pause_nav" else "resumed")
    else:
        assert "error" in result
    paused = confirmed if action == "pause_nav" else not confirmed
    assert responses[-2]["state"] == ("nav_paused" if paused else "navigating")
    assert not responses[-2]["base_available"]
    assert slam.ResumeNav.call_count == (1 if action == "resume_nav" else 0)


@pytest.mark.parametrize("stop", [0, 7, None])
def test_worker_stop_keeps_navigation_paused_until_explicit_resume(monkeypatch, stop):
    replies, slam, _ = run_commands(monkeypatch, [
        "navigate_to", {"method": "stop", "pause_navigation": True}, "get_state",
        "stop", "resume_nav", "get_state"], stop=stop)
    assert replies[1]["ret"] == stop
    assert replies[1]["nav_pause"] == {"status": "paused", "ret": 0}
    assert replies[2]["state"] == "nav_paused" and not replies[2]["base_available"]
    assert replies[3]["nav_pause"]["already_paused"]
    assert replies[3]["nav_pause"]["ret"] is None
    assert replies[3]["nav_pause"]["status"] == "paused"
    assert replies[4]["status"] == "resumed" and replies[5]["state"] == "navigating"
    assert slam.PauseNav.call_count == 2  # stop and final shutdown of resumed navigation
    slam.ResumeNav.assert_called_once()  # explicit resume


@pytest.mark.parametrize("reply", [(3104, None), (False, ""), (0., ""), None,
                                   TimeoutError("timeout"), RuntimeError("lost reply")])
def test_first_uncertain_dispatch_requires_fresh_stop_before_motion(monkeypatch, reply):
    replies, slam, loco = run_commands(monkeypatch, [
        {"method": "navigate_to", "action_id": "B"}, "get_state", "pause_nav", "resume_nav",
        "move", "navigate_to", "wait_nav_done", "stop_nav", "get_state",
        {"method": "navigate_to", "action_id": "C"}, "get_state",
    ], navigate=[reply, (0, "")])
    assert replies[1]["state"] == "nav_unconfirmed" and not replies[1]["base_available"]
    target = replies[1]["navigation"]
    assert target["dispatch_unconfirmed"] and "action_id" not in target
    assert target["attempted_target"]["action_id"] == "B"
    for index in (0, 2, 3, 4, 5, 6):
        assert replies[index]["status"] == "nav_unconfirmed"
        assert replies[index]["terminal"] is False and "stop_nav" in replies[index]["error"]
    assert replies[7]["status"] == "stopped" and replies[8]["base_available"]
    assert replies[9]["status"] == "navigating" and replies[10]["navigation"]["action_id"] == "C"
    assert slam.NavigateTo.call_count == 2 and slam.PauseNav.call_count == 2  # Stop, shutdown.
    assert [event["type"] for event in loco.events].count("nav_start") == 1
    slam.ResumeNav.assert_not_called()
    loco.BeginMove.assert_not_called()


@pytest.mark.parametrize("bad_stop", [(3104, ""), (False, ""), (0., ""), None, TimeoutError("lost")])
def test_unknown_replacement_cannot_reuse_a_pause_or_accept_late_arrival(monkeypatch, bad_stop):
    def setup(index, callbacks, loco, slam):
        if index == 0:
            slam.PauseNav.side_effect = [(0, "A"), bad_stop, (0, "fresh"), (0, "shutdown")]
        if index == 3:
            callbacks["rt/slam_info"](SimpleNamespace(data=json.dumps(
                {"type": "ctrl_info", "data": {"is_arrived": True}})))

    replies, slam, loco = run_commands(monkeypatch, [
        {"method": "navigate_to", "action_id": "A"}, "pause_nav",
        {"method": "navigate_to", "action_id": "B"}, "get_state",
        {"method": "wait_nav_done", "action_id": "A"}, "stop_nav", "get_state",
        "resume_nav", "navigate_to", "move", "stop_nav", "get_state",
        {"method": "navigate_to", "action_id": "C"}, "get_state",
    ], navigate=[(0, ""), (3104, None), (0, "")], before_command=setup)
    assert "3104" in replies[2]["error"] and "stop_nav" in replies[2]["error"]
    for snapshot in (replies[3], replies[6]):
        assert snapshot["state"] == "nav_unconfirmed" and not snapshot["base_available"]
        assert snapshot["navigation"]["action_id"] == "A"
        assert snapshot["navigation"]["attempted_target"]["action_id"] == "B"
    assert replies[4]["status"] == "nav_unconfirmed" and replies[4]["terminal"] is False
    assert "PauseNav" in replies[5]["error"]
    for denied in replies[7:10]:
        assert "stop_nav" in denied["error"]
    assert replies[10]["status"] == "stopped" and replies[11]["base_available"]
    assert replies[12]["status"] == "navigating" and replies[13]["navigation"]["action_id"] == "C"
    assert [event["type"] for event in loco.events].count("nav_stopped") == 1
    assert slam.PauseNav.call_count == 4 and slam.NavigateTo.call_count == 3
    slam.ResumeNav.assert_not_called()
    loco.BeginMove.assert_not_called()


@pytest.mark.parametrize("interrupt", ["deadline", "tilt"])
def test_late_success_cannot_clear_uncertain_dispatch(monkeypatch, interrupt):
    def setup(index, callbacks, loco, slam):
        if index:
            return

        def late_success(*args, **kwargs):
            if interrupt == "deadline":
                import safety_harness as safety
                safety.time.monotonic = lambda: 1.51
            else:
                callbacks["rt/lowstate"](SimpleNamespace(
                    imu_state=SimpleNamespace(rpy=[1.5, 0., 0.]), motor_state=[]))
            return 0, "late"

        slam.NavigateTo.side_effect = late_success

    replies, slam, loco = run_commands(monkeypatch, [
        {"method": "navigate_to", "_expires_at": 1.5}, "get_state", "stop_nav", "get_state",
    ], before_command=setup)
    assert replies[0]["status"] == "nav_unconfirmed" and not replies[1]["base_available"]
    assert replies[2]["status"] == "stopped" and replies[3]["base_available"]
    assert slam.PauseNav.call_count == (2 if interrupt == "tilt" else 1)
    assert all(event["type"] != "nav_start" for event in loco.events)
    slam.ResumeNav.assert_not_called()


@pytest.mark.parametrize("method", ["navigate_to", "resume_nav"])
def test_lost_worker_reply_blocks_new_commands_until_matching_stop(monkeypatch, method):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]))
    import safety_harness as safety

    proxy = safety.SmartMotionProxy.__new__(safety.SmartMotionProxy)
    proxy._req_lock, proxy._dispatch_lock = threading.Lock(), threading.Lock()
    proxy._req_counter, proxy._pending = 0, {}
    sent = []
    stops = iter([{"status": "unconfirmed", "error": "PauseNav failed"}, {"status": "stopped"}])

    def send(cmd):
        sent.append(cmd)
        if cmd["method"] == "stop_nav":
            result = next(stops)
        elif cmd["method"] == "get_state":
            result = {"state": "idle", "base_available": True}
        elif len(sent) == 1:
            return  # The worker's SDK reply never reached the parent.
        else:
            result = {"status": "navigating"}
        proxy._pending[cmd["_req_id"]].put(result)

    proxy._cmd_queue = SimpleNamespace(put=send)
    args = {"x": 1., "y": 0., "yaw": 0.} if method == "navigate_to" else {}
    lost = proxy._call(method, timeout=0., **args)
    assert lost["status"] == "nav_unconfirmed" and "stop_nav" in lost["error"]
    assert "error" in proxy.stop_nav()
    state = proxy.get_state()
    assert state["state"] == "nav_unconfirmed" and not state["base_available"]
    assert state["navigation"]["dispatch_unconfirmed"]
    for denied in (proxy.resume_nav(), proxy.move(.2, 0., 0.), proxy.navigate_to(2., 0., 0.),
                   proxy.wait_nav_done(action_id="A")):
        assert denied["status"] == "nav_unconfirmed" and denied["terminal"] is False
    assert proxy.stop_nav()["status"] == "stopped"
    assert all(cmd["_fresh_pause"] for cmd in sent if cmd["method"] == "stop_nav")
    assert proxy.get_state()["base_available"]
    assert proxy.navigate_to(3., 0., 0.)["status"] == "navigating"
    assert [cmd["method"] for cmd in sent] == [
        method, "stop_nav", "get_state", "stop_nav", "get_state", "navigate_to"]
    assert not proxy._pending


def test_enqueue_failure_and_other_ipc_timeouts_do_not_latch_navigation(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]))
    import safety_harness as safety

    proxy = safety.SmartMotionProxy.__new__(safety.SmartMotionProxy)
    proxy._req_lock, proxy._dispatch_lock = threading.Lock(), threading.Lock()
    proxy._req_counter, proxy._pending = 0, {}
    proxy._cmd_queue = Mock()
    proxy._cmd_queue.put.side_effect = OSError("not sent")
    assert proxy.navigate_to(1., 0., 0.)["queued"] is False
    proxy._cmd_queue.put.side_effect = None
    assert "timeout" in proxy._call("get_state", timeout=0.)["error"]

    def send(cmd):
        proxy._pending[cmd["_req_id"]].put({"status": "navigating"})

    proxy._cmd_queue.put.side_effect = send
    assert proxy.navigate_to(1., 0., 0.)["status"] == "navigating"
    assert proxy._cmd_queue.put.call_count == 3 and not proxy._pending


def test_recovery_after_ipc_loss_never_reuses_a_previous_pause(monkeypatch):
    def setup(index, callbacks, loco, slam):
        if index == 0:
            slam.PauseNav.side_effect = [(0, "A"), (3104, ""), (0, "confirmed")]

    stop = {"method": "stop_nav", "_fresh_pause": True}
    replies, slam, _ = run_commands(monkeypatch, [
        "navigate_to", "pause_nav", stop, "get_state", stop, "get_state",
    ], before_command=setup)
    assert "error" in replies[2] and not replies[3]["base_available"]
    assert replies[4]["status"] == "stopped" and replies[5]["base_available"]
    assert slam.PauseNav.call_count == 3
    slam.ResumeNav.assert_not_called()


def test_safety_pause_after_lost_dispatch_does_not_release_base(monkeypatch):
    replies, slam, _ = run_commands(monkeypatch, [
        "navigate_to", "get_state", "resume_nav", "stop_nav", "get_state",
    ], navigate=[(3104, "")], emergency="tilt")
    assert replies[1]["state"] == "nav_unconfirmed" and not replies[1]["base_available"]
    assert "stop_nav" in replies[2]["error"]
    assert replies[3]["status"] == "stopped" and replies[4]["base_available"]
    assert slam.PauseNav.call_count == 2  # Tilt, explicit stop.
    slam.ResumeNav.assert_not_called()


@pytest.mark.parametrize("reply", [(0, ""), (3104, ""), (False, ""), TimeoutError("timeout")])
def test_replacement_never_resumes_previous_target(monkeypatch, reply):
    replies, slam, _ = run_commands(
        monkeypatch, ["navigate_to", "pause_nav", {"method": "navigate_to", "target_name": "B"}],
        navigate=[(0, ""), reply])
    assert replies[1]["status"] == "paused"
    if isinstance(reply, tuple) and type(reply[0]) is int and reply[0] == 0:
        assert replies[2]["status"] == "navigating" and replies[2]["target"] == "B"
    else:
        assert "error" in replies[2] and "NavigateTo" in replies[2]["error"]
    assert slam.NavigateTo.call_count == 2
    slam.ResumeNav.assert_not_called()


@pytest.mark.parametrize("reason", ["comm_timeout", "tilt"])
@pytest.mark.parametrize("pause", [(0, ""), (False, ""), (3104, ""), TimeoutError("timeout")])
def test_emergency_retains_navigation_on_unconfirmed_pause(monkeypatch, reason, pause):
    replies, slam, loco = run_commands(
        monkeypatch, ["navigate_to", "get_state", "get_state"], pause=pause, emergency=reason)
    events = [e for e in loco.events if e["type"].startswith("safety_stop")]
    confirmed = isinstance(pause, tuple) and type(pause[0]) is int and pause[0] == 0
    assert [e["type"] for e in events] == ["safety_stop" if confirmed else "safety_stop_failed"]
    assert events[0]["reason"] == reason
    assert events[0]["nav_pause"]["status"] == ("paused" if confirmed else "unconfirmed")
    for state in replies[1:3]:
        assert state["base_available"] is confirmed
        assert state["state"] == ("idle" if confirmed else "navigating")
    assert slam.PauseNav.call_count == (1 if confirmed else 2)  # separate shutdown when still active
    slam.ResumeNav.assert_not_called()
    assert loco.BeginStopMove.call_count == 2  # emergency + shutdown
    if reason == "tilt":
        loco.SetFsmId.assert_called_once_with(1)


def test_failed_emergency_cannot_release_base_through_pending_commands(monkeypatch):
    replies, slam, loco = run_commands(
        monkeypatch, ["navigate_to", "wait_nav_done", "move", "resume_nav", "navigate_to",
                      "get_state", "stop_nav", "get_state"], emergency="tilt", pause=(3104, ""))
    assert all("error" in reply for reply in replies[1:5])
    assert not replies[5]["base_available"] and replies[5]["navigation"]["safety_stop_failed"]
    assert replies[6]["status"] == "stopped" and replies[7]["base_available"]
    assert slam.PauseNav.call_count == 2  # emergency + explicit stop_nav
    slam.ResumeNav.assert_not_called()
    slam.NavigateTo.assert_called_once()
    loco.BeginMove.assert_not_called()


def test_comm_timeout_brakes_once_after_a_different_failed_stop(monkeypatch):
    replies, slam, loco = run_commands(
        monkeypatch, ["navigate_to"] + ["get_state"] * 24 + ["resume_nav"],
        emergency="tilt", stop=3104)
    events = [e for e in loco.events if e["type"].startswith("safety_stop")]
    assert [e["reason"] for e in events] == ["tilt", "comm_timeout"]
    assert all(e["type"] == "safety_stop_failed" for e in events)
    assert not replies[-3]["base_available"] and "error" in replies[-2]
    assert loco.BeginStopMove.call_count == 3  # tilt, timeout, shutdown
    slam.ResumeNav.assert_not_called()


def test_new_timeout_ack_does_not_clear_a_previous_emergency_failure(monkeypatch):
    replies, slam, loco = run_commands(
        monkeypatch, [{"method": "navigate_to", "action_id": "goal_A"}] + ["get_state"] * 24 + ["resume_nav"],
        emergency="tilt", pause=(3104, ""))
    events = [e for e in loco.events if e["type"].startswith("safety_stop")]
    assert [e["reason"] for e in events] == ["tilt", "comm_timeout"]
    assert events[-1]["nav_pause"]["status"] == "paused"
    assert all(e["action_id"] == "goal_A" and e["stop_unconfirmed"] for e in events)
    assert replies[-3]["navigation"]["safety_stop_failed"]
    assert not replies[-3]["base_available"] and "error" in replies[-2]
    slam.ResumeNav.assert_not_called()


def test_failed_chassis_protection_cannot_be_cleared_by_slam_alone(monkeypatch):
    replies, _, _ = run_commands(
        monkeypatch, ["navigate_to", "stop_nav", "get_state"], emergency="tilt", stop=3104)
    assert "stop_move" in replies[1]["error"]
    assert not replies[2]["base_available"] and replies[2]["navigation"]["chassis_stop_failed"]


def test_shutdown_does_not_report_navigation_stopped_without_ack(monkeypatch):
    replies, slam, _ = run_commands(monkeypatch, ["navigate_to", "wait_nav_done"], pause=(3104, ""))
    assert "error" in replies[1] and replies[1]["reason"] == "shutdown"
    assert replies[2]["status"] == "shutdown" and "error" in replies[2]["nav_pause"]
    slam.PauseNav.assert_called_once()


@pytest.mark.parametrize("blocked_rpc", ["StopMove", "PauseNav"])
@pytest.mark.parametrize("signal", ["ctrl_info", "pos_info", "paused"])
def test_emergency_owns_target_while_rpc_pending(monkeypatch, blocked_rpc, signal):
    entered, release = threading.Event(), threading.Event()
    future = None

    def hold(result):
        entered.set()
        assert release.wait(5)
        return result

    def before_command(index, callbacks, loco, slam):
        nonlocal future
        if index == 2:
            if blocked_rpc == "StopMove":
                loco.BeginStopMove.return_value = lambda: hold(0)
                slam.PauseNav.side_effect = [(3104, ""), (0, "shutdown")]
            else:
                slam.PauseNav.side_effect = lambda: hold((3104, ""))
            future = pool.submit(callbacks["rt/lowstate"], SimpleNamespace(
                imu_state=SimpleNamespace(rpy=[1.5, 0., 0.]), motor_state=[]))
            assert entered.wait(3)
            if signal != "paused":
                data = ({"is_arrived": True} if signal == "ctrl_info"
                        else {"currentPose": {"x": 1., "y": 0.}})
                callbacks["rt/slam_info"](SimpleNamespace(data=json.dumps({"type": signal, "data": data})))
        elif index == 9:
            release.set()
            future.result(timeout=3)

    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            replies, slam, loco = run_commands(monkeypatch, [
                "navigate_to", "pause_nav" if signal == "paused" else "wait_nav_done",
                "get_state", "get_state", "wait_nav_done", "resume_nav", "move",
                "navigate_to", "stop_nav", "get_state"], before_command=before_command)
        finally:
            release.set()
    if signal != "paused":
        assert "error" in replies[1] and replies[1].get("status") != "arrived"
    for state in replies[2:4]:
        assert not state["base_available"] and state["navigation"]["safety_stop_pending"]
    assert all("error" in result for result in replies[4:9])
    assert not replies[9]["base_available"] and replies[9]["navigation"]["safety_stop_failed"]
    assert "safety_stop_pending" not in replies[9]["navigation"]
    assert [e["type"] for e in loco.events if e["type"].startswith("safety_stop")] == ["safety_stop_failed"]
    loco.SetFsmId.assert_called_once_with(1)
    loco.BeginMove.assert_not_called()
    slam.NavigateTo.assert_called_once()
    slam.ResumeNav.assert_not_called()


def test_stop_also_pauses_external_slam_when_worker_idle(monkeypatch):
    replies, slam, _ = run_commands(monkeypatch, [
        {"method": "stop", "pause_navigation": True}, "get_state", "stop"])
    assert replies[0]["nav_pause"] == {"status": "paused", "ret": 0}
    assert replies[1]["state"] == "idle" and "nav_pause" not in replies[2]
    slam.PauseNav.assert_called_once()
    slam.ResumeNav.assert_not_called()


@pytest.mark.parametrize("command", ["stop", "stop_nav", "move", "navigate_to"])
@pytest.mark.parametrize("reply", [(7, ""), (False, ""), (0., ""), None, TimeoutError("timeout")])
def test_failed_pause_cannot_clear_target_or_start_another_action(monkeypatch, command, reply):
    replies, slam, loco = run_commands(
        monkeypatch, ["navigate_to", command, "get_state"], pause=reply)
    result = replies[1]["nav_pause"] if command == "stop" else replies[1]
    assert "error" in result and "PauseNav" in result["error"]
    assert replies[2]["state"] == "navigating" and not replies[2]["base_available"]
    assert replies[2]["navigation"]["target_pose"]["x"] == 1.
    slam.NavigateTo.assert_called_once()
    slam.ResumeNav.assert_not_called()
    loco.BeginMove.assert_not_called()


@pytest.mark.parametrize("command", ["pause_nav", "stop", "stop_nav", "shutdown"])
def test_wait_handles_controls_in_order_and_never_replays_motion(monkeypatch, command):
    commands = ["navigate_to", "wait_nav_done", "move", "navigate_to", "get_state", "wait_nav_done"]
    if command != "shutdown":
        commands.append(command)
    replies, slam, loco = run_commands(monkeypatch, commands)
    assert "error" in replies[2] and "error" in replies[3]
    assert replies[4]["state"] == "navigating"
    assert "busy" in replies[5]["error"]
    assert replies[6].get("status", replies[6].get("nav_pause", {}).get("status")) == {
        "pause_nav": "paused", "stop": "paused", "stop_nav": "stopped", "shutdown": "shutdown"
    }[command]
    assert replies[1]["status"] == ("paused" if command in ("pause_nav", "stop") else "stopped")
    slam.NavigateTo.assert_called_once()
    slam.ResumeNav.assert_not_called()
    loco.BeginMove.assert_not_called()


@pytest.mark.parametrize("command", ["resume_nav", "move", "navigate_to"])
def test_expired_motion_is_not_dispatched_after_wait(monkeypatch, command):
    replies, slam, loco = run_commands(monkeypatch, [
        "navigate_to", "pause_nav", {"method": command, "_expires_at": 1.}, "get_state"])
    assert "expired" in replies[2]["error"]
    assert replies[3]["state"] == "nav_paused" and not replies[3]["base_available"]
    slam.NavigateTo.assert_called_once()
    slam.ResumeNav.assert_not_called()
    loco.BeginMove.assert_not_called()


def spatial_plugin():
    src = (Path(__file__).resolve().parents[1] / "device.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    tree.body = [node for node in tree.body if isinstance(node, ast.ClassDef)
                 and node.name == "SpatialPlugin"]
    env = {}
    exec(compile(tree, "device.py", "exec"), env)
    spatial = env["SpatialPlugin"].__new__(env["SpatialPlugin"])
    spatial._client, spatial._node, spatial._smart_motion = Mock(), Mock(), None
    return spatial


@pytest.mark.parametrize("action", ["pause_nav", "resume_nav", "stop_nav"])
@pytest.mark.parametrize("reply", [(0, ""), (7, ""), (False, ""), (0., ""), None, TimeoutError("timeout")])
def test_direct_spatial_requires_positive_ack_before_clearing_target(action, reply):
    spatial = spatial_plugin()
    rpc = spatial._client.ResumeNav if action == "resume_nav" else spatial._client.PauseNav
    rpc.side_effect = [reply]
    result = spatial.dispatch(action, {})
    rpc.assert_called_once()
    confirmed = isinstance(reply, tuple) and type(reply[0]) is int and reply[0] == 0
    if confirmed:
        assert result["status"] == {"pause_nav": "paused", "resume_nav": "resumed",
                                    "stop_nav": "stopped"}[action]
    else:
        assert "error" in result and "status" not in result
    if confirmed and action == "stop_nav":
        spatial._node.set_nav_target.assert_called_once_with(None)
    else:
        spatial._node.set_nav_target.assert_not_called()


@pytest.mark.parametrize("reply", [{"error": "timeout"}, {"status": "stopped", "error": "failed"},
                                  {"status": "stopped"}])
def test_smart_spatial_clears_target_only_when_stopped(reply):
    spatial = spatial_plugin()
    spatial._smart_motion = Mock()
    spatial._smart_motion.stop_nav.return_value = reply
    assert spatial.dispatch("stop_nav", {}) == reply
    if "error" in reply:
        spatial._node.set_nav_target.assert_not_called()
    else:
        spatial._node.set_nav_target.assert_called_once_with(None)
    spatial._client.PauseNav.assert_not_called()


@pytest.mark.parametrize("same_goal", [False, True])
def test_late_wait_cannot_take_over_replacement_or_resumed_goal(monkeypatch, same_goal):
    second = "A" if same_goal else "B"
    transition = (["pause_nav", "resume_nav"] if same_goal else
                  ["stop_nav", {"method": "navigate_to", "action_id": second}])
    replies, slam, _ = run_commands(monkeypatch, [
        {"method": "navigate_to", "action_id": "A"}, *transition,
        {"method": "wait_nav_done", "action_id": "A", "wait_generation": 0, "stall_timeout": .15},
        {"method": "wait_nav_done", "action_id": second, "wait_generation": int(same_goal)},
        "get_state", "pause_nav", "get_state",
    ])
    assert replies[3].get("status") == ("wait_superseded" if same_goal else "replaced")
    assert replies[4]["status"] == "paused" and replies[4]["action_id"] == second
    assert replies[5]["state"] == "navigating"
    assert replies[7]["state"] == "nav_paused"
    assert replies[7]["navigation"]["action_id"] == second
    assert slam.ResumeNav.call_count == int(same_goal)


def test_wait_after_terminal_stop_is_not_silently_discarded(monkeypatch):
    replies, _, _ = run_commands(monkeypatch, [
        {"method": "navigate_to", "action_id": "A"}, "stop_nav",
        {"method": "wait_nav_done", "action_id": "A", "wait_generation": 0},
    ])
    assert replies[2].get("status") == "stopped"


@pytest.mark.parametrize("reply", [(0, "delayed"), (3104, ""), TimeoutError("timeout")])
@pytest.mark.parametrize("brake", [0, 3104])
def test_late_resume_cannot_release_target_after_tilt(monkeypatch, reply, brake):
    def setup(index, callbacks, loco, slam):
        if index:
            return
        slam.PauseNav.side_effect = [(0, "manual"), (0, "tilt"), (0, "fresh"), (0, "brake confirmed")]
        loco.BeginStopMove.side_effect = [lambda: brake, lambda: 0, lambda: 0]

        def interrupted():
            # Both safety acknowledgements arrive before ResumeNav returns.
            callbacks["rt/lowstate"](SimpleNamespace(
                imu_state=SimpleNamespace(rpy=[1.5, 0., 0.]), motor_state=[]))
            if isinstance(reply, Exception):
                raise reply
            return reply
        slam.ResumeNav.side_effect = interrupted

    replies, slam, loco = run_commands(monkeypatch, [
        {"method": "navigate_to", "action_id": "resume_target"}, "pause_nav",
        "resume_nav", "get_state", "resume_nav", "move", "navigate_to", "wait_nav_done",
        "stop_nav", "get_state",
    ] + (["stop", "stop_nav", "get_state"] if brake else []), before_command=setup)
    assert replies[2]["status"] == "nav_unconfirmed" and not replies[2]["base_available"]
    assert not replies[3]["base_available"]
    assert replies[3]["navigation"]["action_id"] == "resume_target"
    assert all("error" in r for r in replies[4:8])
    events = [e for e in loco.events if e["type"].startswith("safety_stop")]
    assert len(events) == 1 and events[0]["stop_unconfirmed"]
    assert events[0]["type"] == "safety_stop_failed"
    assert replies[3]["navigation"]["safety_stop_failed"]
    assert events[0]["action_id"] == "resume_target"
    assert not any(e["type"] == "nav_resumed" for e in loco.events)
    assert slam.ResumeNav.call_count == slam.NavigateTo.call_count == 1
    loco.BeginMove.assert_not_called()
    if brake:
        assert "error" in replies[8] and not replies[9]["base_available"]
        assert replies[10]["ret"] == 0
    assert replies[-3]["status"] == "stopped" and replies[-2]["base_available"]
    assert slam.PauseNav.call_count == (4 if brake else 3)


@pytest.mark.parametrize("reply", [(3104, ""), (False, ""), TimeoutError("timeout")])
def test_lost_resume_reply_requires_fresh_pause_before_release(monkeypatch, reply):
    def setup(index, callbacks, loco, slam):
        if not index:
            slam.PauseNav.side_effect = [(0, "manual"), (3104, ""), (0, "fresh")]
    replies, slam, loco = run_commands(monkeypatch, [
        "navigate_to", "pause_nav", "resume_nav", "resume_nav",
        "stop_nav", "get_state", "stop_nav", "get_state",
    ], resume=reply, before_command=setup)
    assert replies[2]["status"] == "nav_unconfirmed" and not replies[2]["base_available"]
    assert "error" in replies[3] and "error" in replies[4]
    assert not replies[5]["base_available"]
    assert replies[6]["status"] == "stopped" and replies[7]["base_available"]
    assert slam.PauseNav.call_count == 3
    slam.ResumeNav.assert_called_once()


def test_late_resume_reply_past_deadline_does_not_start_new_wait(monkeypatch):
    def setup(index, callbacks, loco, slam):
        if index:
            return
        def delayed():
            import safety_harness as safety
            safety.time.monotonic = lambda: 2.
            return 0, "late"
        slam.ResumeNav.side_effect = delayed

    replies, slam, loco = run_commands(monkeypatch, [
        {"method": "navigate_to", "action_id": "goal_A"}, "pause_nav",
        {"method": "resume_nav", "_expires_at": 1.5}, "get_state", "stop_nav", "get_state",
    ], before_command=setup)
    assert replies[2]["status"] == "nav_unconfirmed" and "expired" in replies[2]["error"]
    assert not replies[3]["base_available"] and replies[3]["navigation"]["action_id"] == "goal_A"
    assert replies[4]["status"] == "stopped" and replies[5]["base_available"]
    assert not any(e["type"] == "nav_resumed" for e in loco.events)
    assert slam.PauseNav.call_count == 2
