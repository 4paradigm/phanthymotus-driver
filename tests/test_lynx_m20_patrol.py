import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
from patrol_task import PatrolTask

P = dict(x=1, y=2, yaw=0)
ARGS = dict(waypoints=[P, dict(P, point_type=0)])


@pytest.fixture
def card():
    native = Mock()
    native.feedback = dict(Status=0, ErrorCode=0, Value=0)
    native.basic = dict(HES=0, ControlUsageMode=1, Version="PRO", MotionState=17, Charge=0, Sleep=0)
    native.location = 0
    native.x = 0.0
    native.calls = []

    def request(kind, cmd, items=None):
        native.calls.append((kind, cmd, items))
        if kind == 1004:
            native.feedback = dict(Status=0, ErrorCode=0)
        data = {(1002, 6): native.basic, (1007, 2): dict(Location=native.location),
                (1007, 1): native.feedback}.get((kind, cmd), dict(ErrorCode=0))
        return {"PatrolDevice": {"Type": kind, "Command": cmd, "Items": data}}

    def report(kind, cmd):
        items = ({"BasicStatus": native.basic} if cmd == 6 else {
            "NavStatus": native.feedback, "LocationStatus": {
                "Location": native.location, "PosX": native.x, "PosY": 0.0, "Yaw": 0.0}})
        return time.monotonic(), {"PatrolDevice": {"Type": kind, "Command": cmd, "Items": items}}

    native.submit_patrol_goal.side_effect = lambda items: request(1003, 1, items) and 42
    native.request.side_effect = request
    native.report.side_effect = report
    nodes = SimpleNamespace(native=native, check_patrol_motion=Mock(), lock=threading.Lock(),
                            run_motion=Mock(side_effect=lambda command: command()),
                            values={"motion_info": {"data": dict(vel_x=0, vel_y=0, vel_yaw=0)}})
    return PatrolTask(nodes, "test")


def test_sequence(card):
    n = card.nodes.native
    card.dispatch("start", ARGS)
    n.feedback = dict(Status=4, ErrorCode=0)
    card.tick()
    assert card.dispatch("status", {})["index"] == 0
    for i in range(2):
        n.feedback = dict(Status=3, ErrorCode=0)
        card.tick()
        n.feedback = dict(Status=4, ErrorCode=0x2300)
        card.tick()
    assert card.dispatch("status", {})["state"] == "completed"
    assert [p["PointInfo"] for k, _, p in n.calls if k == 1003] == [1, 0]


@pytest.mark.parametrize("fault", ["estop", "mode", "location", "failure", "timeout"])
def test_abort(card, fault):
    card.dispatch("start", ARGS)
    n = card.nodes.native
    if fault == "estop":
        n.basic["HES"] = 1
    if fault == "mode":
        n.basic["ControlUsageMode"] = 0
    if fault == "location":
        n.location = 1
    if fault == "failure":
        n.feedback = dict(Status=4, ErrorCode=0xA313)
    if fault == "timeout":
        card.deadline = 0
    card.tick()
    s = card.dispatch("status", {})
    assert s["state"] == "failed" and s["reason"]
    assert [k for k, _, _ in n.calls if k in (1003, 1004)] == [1003, 1004]


def test_pause(card):
    card.dispatch("start", ARGS)
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.dispatch("resume", {})["index"] == 0
    assert card.dispatch("cancel", {})["state"] == "cancelled"


def test_validate_all(card):
    with pytest.raises(ValueError):
        card.dispatch("start", dict(waypoints=[P, dict(P, x=float("nan"))]))
    assert not card.nodes.native.calls


def test_unconfirmed_cancel_blocks_restart(card):
    card.dispatch("start", ARGS)
    card.nodes.native.request.side_effect = TimeoutError()
    assert card.dispatch("pause", {})["stop_unconfirmed"]
    with pytest.raises(ValueError):
        card.dispatch("resume", {})
    with pytest.raises(ValueError):
        card.dispatch("start", ARGS)


def test_no_takeover(card):
    n = card.nodes.native
    n.feedback = dict(Status=3, ErrorCode=0)
    assert card.dispatch("start", ARGS)["state"] == "failed"
    assert not any(k in (1003, 1004) for k, _, _ in n.calls)


def test_soft_estop(card):
    card.dispatch("start", ARGS)
    card.interrupt.set()
    card.tick()
    assert card.dispatch("status", {})["reason"] == "soft_estop"


def test_shutdown_cancels(card):
    card.dispatch("start", ARGS)
    card.stop()
    assert card.dispatch("status", {})["state"] == "cancelled"

def test_real_push_and_no_unsupported_query(card):
    n = card.nodes.native
    assert card.dispatch("start", ARGS)["state"] == "running"
    assert [k for k, _, _ in n.calls] == [1003]


def test_missing_stale_push_fails_closed(card):
    n = card.nodes.native
    n.report.side_effect = lambda typ, cmd: (None, None)
    assert card.dispatch("start", ARGS)["state"] == "failed"
    assert not n.calls


def test_native_historical_error_is_not_ignored(card):
    n = card.nodes.native
    n.feedback = dict(Status=0, ErrorCode=41747, Value=0)
    result = card.dispatch("start", ARGS)
    assert result["state"] == "failed" and "41747" in result["reason"]
    assert not n.calls


def test_on_dock_blocks_navigation(card):
    n = card.nodes.native
    n.basic["Charge"] = 2
    assert card.dispatch("start", ARGS)["state"] == "failed"
    assert not n.calls


def test_charge_point_not_patrol(card):
    with pytest.raises(ValueError):
        card.dispatch("start", {"waypoints":[dict(P, point_type=3)]})
    assert not card.nodes.native.calls


def test_push_cache_does_not_accept_unsupported_protocol_reply():
    from basic_server import BasicServerClient
    n = BasicServerClient({})
    good = {"PatrolDevice": {"Type":1002,"Command":6,"Items":{"BasicStatus":{"HES":0}}}}
    bad = {"PatrolDevice": {"Type":1002,"Command":6,"Items":{"ErrorCode":57347}}}
    n._remember(good)
    stamp, data = n.report(1002,6)
    assert stamp is not None and data == good
    n._remember(bad)
    assert n.report(1002,6) == (stamp,good)
    n._close_tcp()
    assert n.report(1002,6) == (None,None)


def test_patrol_submission_does_not_wait_for_arrival():
    from basic_server import BasicServerClient, decode_frame
    client = BasicServerClient({})
    client._tcp = Mock()
    mid = client.submit_patrol_goal({"Value": 0})
    client._tcp.recv.assert_not_called()
    client._tcp.sendall.assert_called_once()
    sent, payload = decode_frame(client._tcp.sendall.call_args.args[0])
    assert sent == mid and payload["PatrolDevice"]["Type"] == 1003


def test_poll_failure_cancels_without_retry(card):
    n = card.nodes.native
    card.dispatch("start", ARGS)
    original = n.request.side_effect

    def request(kind, cmd, items=None):
        if kind == 1007:
            raise TimeoutError("status timeout")
        return original(kind, cmd, items)

    n.request.side_effect = request
    card.tick()
    assert card.report["state"] == "failed"
    assert [k for k, _, _ in n.calls] == [1003, 1004]


def test_handoff_with_delayed_push(card):
    n = card.nodes.native
    card.dispatch("start", ARGS)
    n.feedback = dict(Status=3, ErrorCode=0)
    card.tick()
    original = n.request.side_effect

    def request(kind, cmd, items=None):
        if kind == 1007:
            return {"PatrolDevice": {"Type": kind, "Command": cmd,
                    "Items": dict(Status=0, ErrorCode=0x2300, Value=0)}}
        return original(kind, cmd, items)

    n.request.side_effect = request
    card.tick()
    assert card.report["state"] == "running" and card.report["index"] == 1
    assert n.submit_patrol_goal.call_count == 2


def test_canvas_run_patrol(card):
    schema = card.get_tool()["inputSchema"]
    visible = [a for a in schema["properties"]["action"]["enum"]
               if a not in {"start", "stop", "info", "config"}]
    assert "run_patrol" in visible and visible[0] == "status"
    assert schema["x-action-params"]["run_patrol"]["params"] == ["waypoints_json"]
    assert schema["properties"]["waypoints_json"]["type"] == "string"
    card.dispatch("start", {})
    assert not card.nodes.native.calls
    result = card.dispatch("run_patrol", {"waypoints_json": '[{"x":1,"y":2,"yaw":0,"speed":1}]'})
    assert result["state"] == "running"
    assert card.nodes.native.submit_patrol_goal.call_count == 1
    assert card.nodes.native.calls[0][2]["Speed"] == 1


@pytest.mark.parametrize("raw", [None, "", "bad", "[]", "{}", '[{"x":1,"y":2,"yaw":0},{}]'])
def test_invalid_canvas_route_never_moves(card, raw):
    with pytest.raises(ValueError, match="waypoints_json"):
        card.dispatch("run_patrol", {"waypoints_json": raw})
    assert not card.nodes.native.calls


def mark_pair(card):
    n = card.nodes.native
    n.basic["ControlUsageMode"] = 0
    card.dispatch("mark_here", {})
    n.x = 1.0
    card.dispatch("mark_here", {})
    n.basic["ControlUsageMode"] = 1


def test_canvas_mark_without_motion(card):
    schema = card.get_tool()["inputSchema"]
    assert schema["x-action-params"]["mark_here"]["params"] == []
    assert schema["x-action-params"]["run_marked"]["params"] == ["route_mode", "same_map"]
    mark_pair(card)
    marks = card.dispatch("status", {})["marks"]
    assert [m["name"] for m in marks] == ["A", "B"]
    marks.clear()
    assert len(card.dispatch("undo_mark", {})["marks"]) == 1
    assert card.dispatch("clear_marks", {})["marks"] == []
    assert not card.nodes.native.calls


def test_round_trip_from_a(card):
    mark_pair(card)
    n = card.nodes.native
    n.x = 0.0
    result = card.dispatch("run_marked", dict(route_mode="round_trip", same_map="confirmed"))
    assert result["route_names"] == ["B", "A"]
    for i in range(2):
        n.feedback = dict(Status=3, ErrorCode=0)
        card.tick()
        n.feedback = dict(Status=0, ErrorCode=0x2300)
        card.tick()
    assert card.report["state"] == "completed"
    goals = [p for k, _, p in n.calls if k == 1003]
    assert [g["PosX"] for g in goals] == [1, 0]
    assert all(g["Speed"] == 1 and g["ObsMode"] == 0 for g in goals)


def test_one_way_from_last_mark_and_busy(card):
    mark_pair(card)
    r = card.dispatch("run_marked", dict(route_mode="one_way", same_map="confirmed"))
    assert r["route_names"] == ["A", "B"]
    for action in ("clear_marks", "mark_here", "undo_mark", "run_marked"):
        with pytest.raises(ValueError):
            card.dispatch(action, {})
    card.dispatch("pause", {})
    with pytest.raises(ValueError):
        card.dispatch("clear_marks", {})
    assert len(card.dispatch("cancel", {})["marks"]) == 2


@pytest.mark.parametrize("fault", ["stale", "lost", "moving", "estop", "busy", "duplicate"])
def test_bad_mark_is_read_only(card, fault):
    n = card.nodes.native
    card.dispatch("mark_here", {})
    if fault != "duplicate":
        n.x = 1.0
    if fault == "stale":
        n.report.side_effect = lambda *_: (None, None)
    elif fault == "lost":
        n.location = 1
    elif fault == "moving":
        card.nodes.values["motion_info"]["data"]["vel_x"] = 0.4
    elif fault == "estop":
        n.basic["HES"] = 1
    elif fault == "busy":
        n.feedback["Status"] = 3
    with pytest.raises(ValueError):
        card.dispatch("mark_here", {})
    assert len(card.dispatch("status", {})["marks"]) == 1
    assert not n.calls


def test_marked_run_requires_confirmation_and_valid_mode(card):
    mark_pair(card)
    for args in ({}, {"route_mode": "one_way"}, {"route_mode": "bad", "same_map": "confirmed"}):
        with pytest.raises(ValueError):
            card.dispatch("run_marked", args)
    assert not card.nodes.native.calls


def test_canvas_mark_labels_and_three_point_return(card):
    props = card.get_tool()["inputSchema"]["properties"]
    for key in ("action", "route_mode", "same_map"):
        assert [x["const"] for x in props[key]["oneOf"]] == props[key]["enum"]
    mark_pair(card)
    card.nodes.native.x = 2
    card.dispatch("mark_here", {})
    result = card.dispatch("run_marked", dict(route_mode="round_trip", same_map="confirmed"))
    assert result["route_names"] == ["A", "B", "C", "B", "A"]


def test_no_motion_with_one_mark_or_in_normal_mode(card):
    args = dict(route_mode="round_trip", same_map="confirmed")
    card.dispatch("mark_here", {})
    with pytest.raises(ValueError, match="two_marks"):
        card.dispatch("run_marked", args)
    card.nodes.native.x = 1
    card.dispatch("mark_here", {})
    card.nodes.native.basic["ControlUsageMode"] = 0
    with pytest.raises(ValueError, match="navigation_mode"):
        card.dispatch("run_marked", args)
    assert not card.nodes.native.calls


def test_patrol_sleep_or_chassis_interlock_blocks_goal(card):
    for reason in ("sleep_not_cleared", "chassis_busy"):
        card.nodes.run_motion.side_effect = None
        card.nodes.run_motion.return_value = {"state": "precondition_failed", "reason": reason}
        state = card.dispatch("start", ARGS)
        assert state["state"] == "failed" and state["reason"] == reason
        assert not card.active
        assert not card.nodes.native.calls

def test_marked_route_respects_sleep_interlock(card):
    mark_pair(card)
    card.nodes.run_motion.side_effect = None
    card.nodes.run_motion.return_value = {"state": "precondition_failed", "reason": "sleep_not_cleared"}
    result = card.dispatch("run_marked", dict(route_mode="round_trip", same_map="confirmed"))
    assert result["state"] == "failed"
    assert result["reason"] == "sleep_not_cleared"
    assert not card.active
    assert not card.nodes.native.calls


def test_completed_push_after_timeout_releases_interlock(card):
    card.dispatch("start", ARGS)
    card.nodes.native.feedback = dict(Status=0, ErrorCode=0x2300)
    card.nodes.native.request.side_effect = None
    card.nodes.native.request.return_value = dict(PatrolDevice=dict(Type=1004, Command=1, Items=dict(ErrorCode=0)))
    card.deadline = 0
    card.tick()
    assert card.report["reason"] == "timeout"
    assert not card.active


def test_missing_cancel_code_keeps_interlock(card):
    card.dispatch("start", ARGS)
    card.nodes.native.request.side_effect = None
    card.nodes.native.request.return_value = dict(PatrolDevice=dict(Type=1004, Command=1, Items={}))
    result = card.dispatch("cancel", {})
    assert result["stop_unconfirmed"] and "missing_cancel_error_code" in result["reason"]


def test_mark_after_soft_stop(card):
    card.interrupt.set()
    assert card.dispatch("mark_here", {})["marks"][0]["name"] == "A"
    assert card.interrupt.is_set()
    card.nodes.native.basic["HES"] = 1
    with pytest.raises(ValueError, match="hard_estop"):
        card.dispatch("mark_here", {})


@pytest.mark.parametrize("points", [[P] * 27, [dict(P, timeout=601)]])
@pytest.mark.parametrize("action", ["start", "run_patrol"])
def test_route_limits(card, points, action):
    import json
    args = dict(waypoints=points) if action == "start" else dict(waypoints_json=json.dumps(points))
    with pytest.raises(ValueError):
        card.dispatch(action, args)
    assert not card.nodes.native.calls


def test_route_schema_limits(card):
    route = card.get_tool()["inputSchema"]["properties"]["waypoints"]
    assert route["maxItems"] == 26
    assert route["items"]["properties"]["timeout"]["maximum"] == 600
    assert card.dispatch("start", dict(waypoints=[dict(P, timeout=600)] * 26))["state"] == "running"


def test_old_completion_does_not_confirm_cancel(card):
    card.dispatch("start", ARGS)
    native = card.nodes.native
    native.feedback = dict(Status=0, ErrorCode=0x2300)
    old = native.report(1002, 7)
    native.report.side_effect = None
    native.report.return_value = old
    assert card.dispatch("cancel", {})["stop_unconfirmed"]
    assert card.active


def test_marked_run_after_previous_soft_stop(card):
    mark_pair(card)
    card.interrupt.set()
    result = card.dispatch("run_marked", dict(route_mode="one_way", same_map="confirmed"))
    assert result["state"] == "running"


def test_patrol_contract(card):
    schema = card.get_tool()["inputSchema"]
    assert schema["x-resource"] == ["base", "map"]
    assert set(schema["x-completion"]["actions"]) == {"start", "run_marked", "run_patrol", "resume"}
    assert schema["x-completion"]["timeout"] > 26 * 600
    hooks = schema["x-hooks"]
    assert {"pause", "cancel"} <= {v["action"] for v in hooks.values()}
    assert card.dispatch("start", {})["state"] == "ready"
    assert card.dispatch("stop", {}) == {"state": "idle"}


@pytest.fixture
def events(monkeypatch):
    import queue
    events = queue.Queue()
    monkeypatch.setattr("patrol_task.acp_notify", lambda *args, **kw: events.put(args))
    return events


def test_pause_resume_separate_notifications(card, events):
    from common.vendor_runtime import marked_strings
    first = card.dispatch("start", ARGS)
    aid, = marked_strings(first)
    assert aid == first["action_id"]
    assert not marked_strings(card.dispatch("status", {}))
    card.dispatch("pause", {})
    assert events.empty()
    second = card.dispatch("resume", {})["action_id"]
    assert aid != second
    card.response_sent(aid)
    card.response_sent(aid)
    assert events.get(timeout=1)[:2] == (aid, "cancelled")
    card.response_sent(second)
    assert card.dispatch("stop", {}) == {"state": "idle"}
    assert events.get(timeout=1)[:2] == (second, "cancelled")
    card.dispatch("cancel", {})
    assert events.empty()


@pytest.mark.parametrize("outcome", ["completed", "error"])
def test_acp_terminal(card, events, outcome):
    aid = card.dispatch("run_patrol", {"waypoints_json": '[{"x":1,"y":2,"yaw":0}]'})["action_id"]
    card.response_sent(aid)
    if outcome == "completed":
        card.nodes.native.feedback = dict(Status=3, ErrorCode=0)
        card.tick()
        card.nodes.native.feedback = dict(Status=0, ErrorCode=0x2300)
        card.tick()
    else:
        card.nodes.native.request.side_effect = TimeoutError()
        assert card.dispatch("stop", {})["stop_unconfirmed"]
        assert card.active
    assert events.get(timeout=1)[:2] == (aid, outcome)


def test_mark_motion_data_and_threshold(card):
    card.nodes.values["motion_info"]["data"].update(vel_x=0.07, vel_yaw=0.09)
    card.dispatch("mark_here", {})
    card.nodes.values.clear()
    with pytest.raises(ValueError, match="missing_motion"):
        card.dispatch("mark_here", {})


def test_http_acp_marked_cancel(card, monkeypatch):
    import json
    import queue
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from common.vendor_runtime import DriverBundle, marked_strings

    calls = queue.Queue()

    class Receiver(BaseHTTPRequestHandler):
        def do_POST(self):
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            self.send_response(200)
            self.end_headers()
            calls.put((self.path, payload))

    with HTTPServer(("127.0.0.1", 0), Receiver) as server:
        monkeypatch.setenv("AGENT_CORE_URL", f"http://127.0.0.1:{server.server_port}")
        monkeypatch.setenv("NO_PROXY", "127.0.0.1")
        server.timeout = 3
        mark_pair(card)
        bundle = DriverBundle([card])
        reply = bundle.dispatch("patrol_task", dict(action="run_marked", route_mode="one_way", same_map="confirmed"))
        aid, = marked_strings(reply)
        bundle.action_response_sent(aid)
        bundle.dispatch("patrol_task", {"action": "cancel"})
        server.handle_request()
        path, body = calls.get_nowait()
        assert path == "/api/acp/complete"
        assert body["action_id"] == aid and body["status"] == "cancelled"
        assert body["result"]["state"] == "cancelled"


@pytest.mark.parametrize("args", [{}, {"same_map": "confirmed", "route_mode": "bad"},
                                   {"same_map": "confirmed", "route_mode": "one_way"}])
def test_invalid_marked_start_preserves_estop(card, args):
    card.interrupt.set()
    with pytest.raises(ValueError):
        card.dispatch("run_marked", args)
    assert card.interrupt.is_set()


def test_estop_during_route_check_blocks_submission(card):
    mark_pair(card)
    card.nodes.check_patrol_motion.side_effect = card.notify_estop
    with pytest.raises(ValueError, match="soft_estop"):
        card.dispatch("run_marked", dict(route_mode="one_way", same_map="confirmed"))
    assert card.interrupt.is_set()
    card.nodes.native.submit_patrol_goal.assert_not_called()


@pytest.mark.parametrize("action", ["pause", "cancel", "navigation"])
def test_interrupt_during_poll_prevents_next_goal(card, action):
    from concurrent.futures import ThreadPoolExecutor
    card.dispatch("start", ARGS)
    native = card.nodes.native
    native.feedback = dict(Status=3, ErrorCode=0)
    card.tick()
    poll = threading.Event()
    release = threading.Event()
    request = native.request.side_effect

    def delayed(kind, *args):
        if kind == 1007:
            poll.set()
            assert release.wait(3)
        return request(kind, *args)

    native.request.side_effect = delayed
    native.feedback = dict(Status=0, ErrorCode=0x2300)
    with ThreadPoolExecutor(2) as pool:
        worker = pool.submit(card.tick)
        assert poll.wait(1)
        try:
            stop = (pool.submit(card.cancel_navigation, Mock()) if action == "navigation"
                    else pool.submit(card.dispatch, action, {}))
            assert card.stop_requested.wait(1)
        finally:
            release.set()
        worker.result()
        assert stop.result()["state"] == ("paused" if action == "pause" else "cancelled")
    assert native.submit_patrol_goal.call_count == 1
    assert not card.stop_requested.is_set()


def test_pause_at_goal_handoff_resumes_next_point(card):
    from concurrent.futures import ThreadPoolExecutor
    card.dispatch("start", ARGS)
    native = card.nodes.native
    native.feedback = dict(Status=3, ErrorCode=0)
    card.tick()
    native.feedback = dict(Status=0, ErrorCode=0x2300)
    with ThreadPoolExecutor(1) as pool:
        def before_submit(command):
            nonlocal pause
            pause = pool.submit(card.dispatch, "pause", {})
            assert card.stop_requested.wait(1)
            return command()

        pause = None
        card.nodes.run_motion.side_effect = before_submit
        card.tick()
        assert pause.result()["state"] == "paused"
    assert native.submit_patrol_goal.call_count == 1
    card.nodes.run_motion.side_effect = lambda command: command()
    assert card.dispatch("resume", {})["index"] == 1
    assert native.submit_patrol_goal.call_count == 2
