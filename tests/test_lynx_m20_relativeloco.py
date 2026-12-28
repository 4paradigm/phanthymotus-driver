"""M20 Pro card admission, arbitration and completion with synthetic vendor replies."""

import math
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import yaml

from common.vendor_runtime import DriverBundle, marked_strings
from deep_robotics.lynx_m20 import relativeloco as relative
from test_lynx_m20_driver import DRIVER, m20


def packet(kind, command, **items):
    return {"PatrolDevice": {"Type": kind, "Command": command, "Items": items}}


class Navigator:
    enabled = True

    def __init__(self):
        self.submitted = threading.Event()
        self.sent = []
        self.status = 0
        self.location = {"Location": 0}
        self.pose = {"Location": 0, "PosX": 1., "PosY": 2., "PosZ": .4, "Yaw": math.pi / 2}
        self.final = {"Location": 0, "PosX": .5, "PosY": 3., "PosZ": .4, "Yaw": math.pi}
        self.calls = []
        self.feedback = {"reply_state": "received", "request_id": 8,
                         "reply": packet(1003, 1, Status=4, ErrorCode=0x2300, Value=0)}
        self.pre_send = lambda: None
        self.ack = 0

    def latest_estop(self):
        return getattr(self, 'basic', (None, {"state": "waiting"}))

    def request(self, kind, command, items=None, *, before_send=None):
        if before_send is not None:
            before_send()
        self.calls.append((kind, command))
        if not self.frozen:
            self.nodes._received_at["motion_info"] = time.monotonic()
        if (kind, command) == (1007, 1):
            in_flight = self.sent and self.feedback["reply_state"] == "pending" and (1004, 1) not in self.calls
            return packet(kind, command, Status=3 if in_flight else self.status, ErrorCode=0, Value=0)
        if (kind, command) == (2002, 1):
            return packet(kind, command, **self.location)
        if (kind, command) == (1007, 2):
            return packet(kind, command, **(self.final if self.sent else self.pose))
        if (kind, command) == (1004, 1):
            return packet(kind, command, ErrorCode=self.ack)
        raise AssertionError("unexpected vendor command")

    def submit_navigation_goal(self, items, *, before_send):
        self.pre_send()
        with before_send():
            self.sent.append(items)
        self.submitted.set()
        return {"state": "submitted", "request_id": 8}

    def navigation_goal_feedback(self):
        return self.feedback


@pytest.fixture
def rig(monkeypatch):
    native = Navigator()
    now = time.monotonic()
    nodes = SimpleNamespace(
        native=native, lock=threading.Lock(), is_pro=True,
        battery_feedback=lambda **kw: {"topic": "/BATTERY_DATA", "min_soc_percent": 66, "age_ms": 1.},
        robot=SimpleNamespace(count_publishers=lambda topic: int(topic == "/MOTION_INFO")),
        _motion_condition=threading.Condition(), _motion_command=None, _motion_shutdown=False,
        _received_at={"hard_estop": now, "motion_info": now},
        values={"hard_estop": {"value": 0}, "motion_info": {"data": {
            "motion_state": {"state": 17}, "vel_x": 0, "vel_y": 0, "vel_yaw": 0}}},
        publish_motion_event=Mock(), stop_velocity=Mock(return_value={}),
    )
    card = nodes.relativeloco = relative.RelativeLoco(nodes)
    card.POLL = .005
    native.nodes = nodes
    native.frozen = False
    bundle = DriverBundle([card, m20.M20MotionPlugin(nodes), m20.M20ProNavigationPlugin(nodes),
                           m20.M20DevicePlugin(nodes), m20.M20ChargePlugin(nodes)])
    notified = threading.Event()
    reports = []

    def notify(*args):
        reports.append(args)
        notified.set()

    monkeypatch.setattr(relative, "acp_notify", notify)

    def call(action, **args):
        return bundle.dispatch("relativeloco", {"action": action, **args})

    def move(**args):
        response = call("run", **{"x_m": 1, "y_m": .5, "yaw_deg": 90, **args})
        assert response["state"] == "queued"
        [action_id] = marked_strings(response)
        bundle.action_response_sent(action_id)
        return str(action_id)

    def terminal():
        assert notified.wait(5), call("status")
        [(action_id, status, result, name)] = reports
        assert name == "relativeloco" and status == result["state"]
        assert action_id == result["action_id"] == call("status")["action_id"]
        return result

    yield SimpleNamespace(native=native, nodes=nodes, card=card, bundle=bundle, notified=notified,
                          call=call, move=move, terminal=terminal)
    card.stop()


@pytest.mark.parametrize("enabled", [None, False, True])
def test_registration_and_lifecycle(enabled):
    cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    if enabled is None:
        cfg.pop("relativeloco")
    elif enabled is False:
        cfg["relativeloco"]["enabled"] = False
    cfg["battery"]["enabled"] = False
    nodes = Mock(is_pro=True, streams={}, rtsp_streams={})
    nodes.lock = threading.Lock()
    nodes._received_at = {}
    nodes.values = {}
    nodes.native.latest_estop.return_value = (None, {"state": "waiting"})
    with patch.object(m20, "M20Nodes", return_value=nodes):
        bundle = DriverBundle(m20.build_plugins(cfg, "test", Mock()))
    tools = [t for t in bundle.get_all_tools() if t["name"] == "relativeloco"]
    assert len(tools) == int(enabled is not False)
    if tools:
        assert tools[0]["inputSchema"]["x-completion"]["actions"] == ["ros2", "run"]
        for action in ("info", "start", "stop", "status", "cancel"):
            bundle.dispatch("relativeloco", {"action": action})
        nodes.native.request.assert_not_called()
        nodes.native.submit_navigation_goal.assert_not_called()
    dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
    assert "relative_pose.py" in dockerfile and "relativeloco.py" in dockerfile and "relative_ros.py" in dockerfile
    assert "relative_motion.py" in dockerfile


def test_canvas_choices_and_no_legacy_movement(rig):
    schema = rig.card.get_tool()["inputSchema"]
    assert schema["x-is-dangerous"] is True
    props = schema["properties"]
    assert set(props) == {"action", "x_m", "y_m", "yaw_deg"}
    assert props["action"]["enum"] == ["ros2", "cancel", "status", "check_ros2", "run", "check"]
    assert [o["title"] for o in props["action"]["oneOf"]] == [
        "ROS 2 移动（无绕障）", "stop", "查状态（不动作）", "检查 ROS 2（不动作）",
        "run（原厂导航）", "检查定位（不动作）"]
    assert schema["x-action-params"]["cancel"]["params"] == []
    for action in ("move", "preview", "run"):
        with pytest.raises(ValueError):
            rig.call(action, x_m=.1, confirm=True)
    with pytest.raises(ValueError, match="均为零"):
        rig.call("run")
    assert rig.call("cancel", x_m=.1)["state"] == "idle"
    assert not rig.native.calls and not rig.native.sent


def test_info_checks_availability_without_moving(rig):
    info = rig.call("info", instance_id="offline")
    assert "已识别为 M20 Pro，原厂导航已启用" in info["description"]
    assert "/HES_STATUS" in info["description"]
    rig.nodes.is_pro = False
    rig.native.enabled = False
    assert "未识别为 M20 Pro" in rig.call("info")["description"]
    assert "原厂导航未启用" in rig.call("info")["description"]
    assert not rig.native.calls


def test_run_uses_fresh_origin_and_checks_both_axes(rig):
    r = rig
    action_id = r.move()
    result = r.terminal()
    assert result["state"] == "completed" and result["action_id"] == action_id
    assert result["arrival_verified"] and result["distance_m"] < 1e-6
    assert "朝向误差 0.0°" in rig.call("info")["description"]
    [goal] = r.native.sent
    assert goal["PosX"] == pytest.approx(.5) and goal["PosY"] == pytest.approx(3)
    assert goal["AngleYaw"] == pytest.approx(math.pi)
    assert goal["PointInfo"] == 1 and goal["ObsMode"] == 0 and goal["Speed"] == 1
    assert r.native.calls.count((1007, 2)) >= 4


@pytest.mark.parametrize("items", [{"HES": 0}, {"BasicStatus": {"HES": 0}}])
def test_native_hes_without_ros_matches_field_input(rig, items):
    rig.nodes._received_at.pop("hard_estop")
    rig.nodes.values.pop("hard_estop")
    with pytest.raises(ValueError, match="硬急停反馈缺失或过期"):
        rig.call("run", x_m=.1)
    assert not rig.native.sent
    rig.native.basic = (time.monotonic(), packet(1002, 6, **items))
    assert "硬急停来源 1002/6" in rig.call("info")["description"]
    rig.native.final = dict(rig.native.pose, PosY=2.1)
    reply = rig.call("run", x_m=.1)
    rig.bundle.action_response_sent(reply["action_id"])
    assert rig.terminal()["arrival_verified"]
    assert len(rig.native.sent) == 1


@pytest.mark.parametrize("ros,items,age", [
    (None, {"HES": 0}, 2.6), (None, {"BasicStatus": {"Gait": 1}}, 0),
    (0, {"HES": 1}, 0), (1, {"HES": 0}, 0), (0, {"HES": False}, 0),
    (None, {"HES": 0, "BasicStatus": {"HES": 1}}, 0),
    (None, {"HES": "0"}, 0), (None, {"HES": -1}, 0),
])
def test_unsafe_or_conflicting_feedback_is_rejected(rig, ros, items, age):
    if ros is None:
        rig.nodes._received_at.pop("hard_estop")
    else:
        rig.nodes.values["hard_estop"]["value"] = ros
    rig.native.basic = time.monotonic() - age, packet(1002, 6, **items)
    with pytest.raises(ValueError, match="硬急停"):
        rig.move()
    assert not rig.native.sent


@pytest.mark.parametrize("bad", [None, (1, None), ("bad", {}), (float("nan"), {})])
def test_bad_native_snapshot_blocks_run_but_not_driver_start(rig, bad):
    rig.native.basic = bad
    assert rig.call("start")["state"] == "ready"
    with pytest.raises(ValueError, match="硬急停反馈"):
        rig.move()
    assert not rig.native.sent


def test_new_corrupt_native_report_overrides_clear_ros(rig):
    rig.native.basic = (None, {"state": "invalid", "report": "1002:6"})
    with pytest.raises(ValueError, match="硬急停"):
        rig.move()
    assert not rig.native.sent


@pytest.mark.parametrize("fields", [{"HES": 1}, {"HES": "0"}])
def test_partial_report_never_clears_a_veto(rig, fields):
    client = m20.BasicServerClient({})
    rig.native.latest_estop = client.latest_estop
    client._remember(packet(1002, 6, **fields))
    client._remember(packet(1002, 6, BasicStatus={"Gait": 0}))
    with pytest.raises(ValueError, match="硬急停"):
        rig.move()
    client._remember(packet(1002, 6, HES=0))
    before = client.latest_estop()
    client._remember(packet(1002, 6, BasicStatus={"Gait": 1}))
    assert client.latest_estop() == before
    assert "1002/6" in rig.call("info")["description"]
    assert not rig.native.sent


def test_cancel_during_last_feedback_read_prevents_write(rig):
    def interrupt():
        rig.call("cancel")
        return None, {}
    rig.native.pre_send = lambda: setattr(rig.native, "latest_estop", interrupt)
    rig.move()
    assert rig.terminal()["state"] == "cancelled"
    assert not rig.native.sent and (1004, 1) not in rig.native.calls


def test_send_failure_without_id_keeps_interlock_no_global_cancel(rig):
    def fail(items, before_send):
        with before_send():
            raise BrokenPipeError()
    rig.native.submit_navigation_goal = fail
    rig.move()
    result = rig.terminal()
    assert result["stop_unconfirmed"] and "request_id" not in result
    assert (1004, 1) not in rig.native.calls and not rig.native.sent


def test_lost_connection_cannot_cancel_an_unknown_goal(rig):
    rig.native.feedback["reply_state"] = "connection_lost"
    rig.move()
    assert rig.terminal()["stop_unconfirmed"]
    assert (1004, 1) not in rig.native.calls


def test_late_pose_still_needs_two_consecutive_matches(rig):
    old = rig.native.request
    samples = [rig.native.pose, rig.native.pose, rig.native.final, rig.native.final]
    def sample(kind, command, **kwargs):
        if (kind, command) == (1007, 2) and rig.native.sent:
            rig.native.final = samples.pop(0)
        return old(kind, command, **kwargs)
    rig.native.request = sample
    rig.move()
    assert rig.terminal()["arrival_verified"] and not samples


def test_only_turn(rig):
    rig.native.final = dict(rig.native.pose, Yaw=0)
    rig.move(x_m=0, y_m=0, yaw_deg=-90)
    assert rig.terminal()["arrival_verified"]
    [goal] = rig.native.sent
    assert (goal["PosX"], goal["PosY"], goal["AngleYaw"]) == (1, 2, 0)


@pytest.mark.parametrize("args", [{"confirm": False}, {"confirm": 1}, {"confirm": "true"},
                                  {"x": 1}, {"x_m": 0, "y_m": 0, "yaw_deg": 0}])
def test_unsafe_or_misspelled_input_never_calls_vendor(rig, args):
    with pytest.raises(ValueError):
        rig.move(**args)
    assert not rig.native.calls and not rig.native.sent


@pytest.mark.parametrize("failure", ["model", "disabled", "stream", "old", "estop", "unknown",
                                      "not_standing", "moving", "bad_speed", "shutdown"])
def test_interlocks_before_admission(rig, failure):
    nodes = rig.nodes
    motion = nodes.values["motion_info"]["data"]
    if failure == "model":
        nodes.is_pro = False
    elif failure == "disabled":
        rig.native.enabled = False
    elif failure == "stream":
        nodes._motion_command = {"transport": "native"}
    elif failure == "old":
        nodes._received_at["motion_info"] -= 4
    elif failure == "estop":
        nodes.values["hard_estop"]["value"] = 1
    elif failure == "unknown":
        nodes.values["hard_estop"]["value"] = False
    elif failure == "not_standing":
        motion["motion_state"]["state"] = 4
    elif failure == "moving":
        motion["vel_yaw"] = .6
    elif failure == "bad_speed":
        motion["vel_x"] = math.nan
    elif failure == "shutdown":
        nodes._motion_shutdown = True
    with pytest.raises(ValueError):
        rig.move()
    assert not rig.native.sent and not rig.native.calls


@pytest.mark.parametrize("state", [1, 2, 3, 5, 255, 999, False])
def test_occupied_or_unknown_navigation_does_not_cancel_another_owner(rig, state):
    rig.native.status = state
    rig.move()
    assert rig.terminal()["state"] == "error"
    assert not rig.native.sent and (1004, 1) not in rig.native.calls


def test_no_pose_no_command(rig):
    rig.native.pose["Location"] = 1
    rig.move()
    assert rig.terminal()["state"] == "error"
    assert not rig.native.sent and (1004, 1) not in rig.native.calls


@pytest.mark.parametrize("mode", ["bad_yaw", "drift", "old_id", "wrong_point", "rejected",
                                   "frozen", "no_location", "small_turn", "small_move"])
def test_no_false_arrival_or_stray_cancel(rig, mode):
    n = rig.native
    args = {}
    if mode == "bad_yaw":
        n.final["Yaw"] = 2.6
    elif mode == "drift":
        n.final["PosX"] += .3
    elif mode == "old_id":
        n.feedback["request_id"] -= 1
    elif mode == "wrong_point":
        n.feedback["reply"]["PatrolDevice"]["Items"]["Value"] = 1
    elif mode == "rejected":
        n.feedback["reply"]["PatrolDevice"]["Items"]["ErrorCode"] = 0xA341
    elif mode == "frozen":
        n.frozen = True
    elif mode == "no_location":
        n.final["Location"] = 1
    elif mode in ("small_move", "small_turn"):
        n.final = dict(n.pose)
        args = dict(x_m=.05 if mode == "small_move" else 0, y_m=0, yaw_deg=2 if mode == "small_turn" else 0)
    rig.move(**args)
    result = rig.terminal()
    assert result["state"] == "error" and not result["arrival_verified"]
    assert rig.call("status")["stop_unconfirmed"]
    assert len(n.sent) == 1 and (1004, 1) not in n.calls
    with pytest.raises(ValueError):
        rig.move()


def test_cancel_before_send_never_touches_global_navigation(rig):
    rig.native.pre_send = lambda: rig.bundle.dispatch("navigation", {"action": "cancel"})
    rig.move()
    assert rig.terminal()["state"] == "cancelled"
    assert not rig.native.sent and (1004, 1) not in rig.native.calls


def test_stop_while_waiting_for_response_hook(rig):
    reply = rig.call("run", x_m=.5)
    stop = rig.call("stop")
    assert stop["state"] == "idle" and stop["cancellation"] == "cancelling"
    assert stop["stop_unconfirmed"] and "尚未确认停稳" in stop["message"]
    status = rig.call("status")
    assert status["state"] == "cancelling" and status["stop_unconfirmed"]
    assert rig.call("info")["last"] == status
    rig.bundle.action_response_sent(reply["action_id"])
    assert rig.terminal()["state"] == "cancelled"
    assert not rig.native.sent and not rig.native.calls


def test_terminal_reply_during_cancel_queue_suppresses_global_write(rig):
    rig.native.feedback.update(reply_state="pending", active_confirmed=True)
    request = rig.native.request

    def late_reply(kind, command, **kwargs):
        if kind == 1004:
            rig.native.feedback["reply_state"] = "received"
        return request(kind, command, **kwargs)

    rig.native.request = late_reply
    rig.move()
    assert rig.native.submitted.wait(1)
    rig.call("cancel")
    assert rig.terminal()["stop_unconfirmed"]
    assert (1004, 1) not in rig.native.calls


def test_other_base_writes_in_flight_or_without_new_feedback(rig):
    with rig.card.other_control():
        with pytest.raises(ValueError):
            rig.move()
    with pytest.raises(ValueError, match="反馈"):
        rig.move()
    rig.nodes._stand_transition = object()
    with pytest.raises(ValueError, match="站立"):
        rig.move()
    assert not rig.native.calls and not rig.native.sent


def test_guard_rechecks_inside_tcp_lock(rig):
    rig.native.pre_send = lambda: rig.nodes.values["hard_estop"].update(value=1)
    rig.move()
    assert rig.terminal()["state"] == "error"
    assert not rig.native.sent and (1004, 1) not in rig.native.calls


def periodic_feedback(rig):
    def tick():
        while not rig.notified.wait(.01):
            with rig.nodes.lock:
                rig.nodes._received_at["motion_info"] = time.monotonic()
    worker = threading.Thread(target=tick, daemon=True)
    worker.start()
    return worker


@pytest.mark.parametrize("card, action", [("navigation", "cancel"), ("motion", "stopmotion"),
                                          ("relativeloco", "cancel"), ("relativeloco", "stop")])
def test_cancel_has_one_owner_and_requires_a_new_stationary_sample(rig, card, action):
    rig.native.feedback.update(reply_state="pending", active_confirmed=True)
    rig.move()
    assert rig.native.submitted.wait(1)
    for tool, command in (("motion", "axis"), ("navigation", "goal"), ("charging", "stop_charging"),
                          ("device", "mode"), ("motion", "lie"), ("relativeloco", "run")):
        with pytest.raises(ValueError):
            rig.bundle.dispatch(tool, {"action": command, "x_m": .2})
    worker = periodic_feedback(rig)
    rig.bundle.dispatch(card, {"action": action})
    result = rig.terminal()
    worker.join(1)
    assert result["state"] == "cancelled" and not result["stop_unconfirmed"]
    assert rig.native.calls.count((1004, 1)) == 1
    assert rig.call("cancel")["state"] == "idle"


def test_uncertain_cancel_latches_until_new_idle_feedback(rig):
    rig.native.feedback.update(reply_state="pending", active_confirmed=True)
    rig.move()
    assert rig.native.submitted.wait(1)
    rig.call("cancel")
    result = rig.terminal()
    assert result["state"] == "error" and result["stop_unconfirmed"]
    assert result["cancel_acknowledged"]
    with pytest.raises(ValueError):
        rig.bundle.dispatch("motion", {"action": "velocity"})
    rig.nodes.values["motion_info"]["data"]["motion_state"]["state"] = 4
    timer = threading.Timer(.05, lambda: rig.nodes._received_at.update(motion_info=time.monotonic()))
    timer.start()
    check = rig.call("cancel")
    assert check["stop_verified"] and not check["stop_unconfirmed"]
    timer.join()
    assert rig.native.calls.count((1004, 1)) == 1


def test_timeout_never_resubmits_goal(rig):
    rig.card.TIMEOUT = .05
    rig.native.feedback.update(reply_state="pending", active_confirmed=True)
    rig.native.ack = 1
    rig.move()
    result = rig.terminal()
    assert result["state"] == "error" and result["stop_unconfirmed"]
    assert len(rig.native.sent) == 1 and rig.native.calls.count((1004, 1)) == 1


def test_stop_during_navigation_and_no_restart(rig):
    rig.native.feedback.update(reply_state="pending", active_confirmed=True)
    rig.move()
    assert rig.native.submitted.wait(1)
    worker = periodic_feedback(rig)
    rig.card.stop()
    worker.join(1)
    assert rig.terminal()["state"] == "cancelled"
    with pytest.raises(ValueError):
        rig.move()
    assert rig.native.calls.count((1004, 1)) == 1


@pytest.mark.parametrize("action, expected", [("stop", [1]), ("soft_estop", [1, 2])])
def test_stop_invalidates_stand_even_when_feedback_is_already_in_flight(rig, action, expected):
    entered, release = threading.Event(), threading.Event()
    sent, threads = [], []

    def read_motion():
        threads.append(threading.current_thread())
        entered.set()
        assert release.wait(2)
        return {"state": 1}

    rig.nodes.motion_summary = read_motion
    rig.nodes.publish_motion_state = lambda value: sent.append(value) or {}
    rig.bundle.dispatch("motion", {"action": "stand", "transport": "ros2"})
    try:
        assert entered.wait(1)
        rig.bundle.dispatch("motion", {"action": action, "transport": "ros2"})
    finally:
        release.set()
    threads[0].join(1)
    assert not threads[0].is_alive() and sent == expected


def test_failed_mcp_admission_write_blocks_all_native_requests(rig):
    reply = rig.call("run", x_m=-.1)
    rig.bundle.action_response_failed(reply["action_id"])
    result = rig.terminal()
    assert result["state"] == "error" and result["stage"] == "admission"
    assert result["goal_sent"] is False
    assert not rig.native.sent and not rig.native.calls


def test_read_only_check_no_residual_action_and_preserves_last_result(rig):
    rig.native.pose["Location"] = 1
    rig.move(x_m=-.1, y_m=0, yaw_deg=0)
    result = rig.terminal()
    assert result["stage"] == "origin" and result["goal_sent"] is False
    assert "Location=1" in result["error"]
    rig.native.pose["Location"] = 0
    seen = len(rig.native.calls)
    check = rig.call("check", x_m=-.1, y_m=0, yaw_deg=0)
    assert check["state"] == "ok" and check["source"] == "1007/2"
    assert not check["goal_sent"]
    status = rig.call("status", x_m=-.1)
    assert status["action_id"] == result["action_id"] and next(iter(status)) == "message"
    assert "未发目标" in status["message"] and "Location=1" in status["message"]
    assert rig.call("info")["description"].startswith(status["message"])
    assert rig.native.calls[seen:] == [(1007, 2)] and not rig.native.sent


@pytest.mark.parametrize("bad", [1, -1, "0", False, 0.0, None])
def test_explicit_bad_location_never_replaced(rig, bad):
    rig.native.pose["Location"] = bad
    result = rig.call("check")
    assert result["state"] == "error" and "Location" in result["message"]
    rig.move()
    assert rig.terminal()["goal_sent"] is False
    assert (2002, 1) not in rig.native.calls and not rig.native.sent


@pytest.mark.parametrize("location", [{}, {"Location": 1}, {"Location": False},
                                       {"Location": 0, "ErrorCode": 0xE00A}])
def test_separate_location_query_must_succeed(rig, location):
    del rig.native.pose["Location"]
    rig.native.location = location
    rig.move()
    result = rig.terminal()
    assert result["stage"] == "origin" and "2002/1" in result["error"]
    assert rig.native.calls == [(1007, 1), (1007, 2), (2002, 1)] and not rig.native.sent


def test_missing_location_only_and_fresh_separate_status_for_backward_target(rig):
    del rig.native.pose["Location"]
    rig.native.final = dict(rig.native.pose, PosY=1.9)
    rig.move(x_m=-.1, y_m=0, yaw_deg=0)
    result = rig.terminal()
    assert result["location_source"] == "1007/2 + 2002/1" and result["arrival_verified"]
    assert len(rig.native.sent) == 1 and rig.native.sent[0]["PosY"] == pytest.approx(1.9)
    assert rig.native.calls == [(1007, 1)] + [(1007, 2), (2002, 1)] * 4


@pytest.mark.parametrize("items,reason", [({}, "缺少"), ({"ErrorCode": 0xE00A}, "0xE00A"),
                                          ({"PosX": 0, "PosY": 0, "PosZ": 0}, "Yaw")])
def test_partial_or_error_only_frame_is_not_repaired(rig, items, reason):
    rig.native.pose = items
    rig.move()
    assert reason in rig.terminal()["error"]
    assert (2002, 1) not in rig.native.calls and not rig.native.sent


def test_location_lost_after_write_does_not_hide_failure_or_issue_stray_cancel(rig):
    rig.native.final["Location"] = 1
    rig.move()
    result = rig.terminal()
    assert result["stage"] == "navigating" and result["goal_sent"] is True
    message = rig.call("status")["message"]
    assert "Location=1" in message and "停稳未确认" in message
    assert (1004, 1) not in rig.native.calls


def test_pending_without_progress_does_not_own_a_global_navigation_task(rig):
    rig.native.feedback = {"reply_state": "pending", "request_id": 8}
    rig.move()
    assert rig.native.submitted.wait(1)
    rig.call("cancel")
    result = rig.terminal()
    assert result["state"] == "error" and result["stop_unconfirmed"]
    assert "未发全局取消" in result["cancel_error"]
    assert (1004, 1) not in rig.native.calls


def test_error_code_without_value_preserved(rig):
    rig.native.feedback["reply"] = packet(1003, 1, ErrorCode=0xA341)
    rig.move()
    result = rig.terminal()
    assert "0xA341" in result["error"] and result["goal_sent"] is True
    assert (1004, 1) not in rig.native.calls


def test_late_progress_has_one_extra_read_and_only_one_cancel_write(rig):
    rig.native.feedback = {"reply_state": "pending", "request_id": 8}
    native_request = rig.native.request
    observations = []

    def request(kind, command, **kwargs):
        if (kind, command) == (1007, 1) and rig.native.sent and (1004, 1) not in rig.native.calls:
            observations.append(command)
            if len(observations) == 2:
                rig.native.feedback["active_confirmed"] = True
        return native_request(kind, command, **kwargs)

    rig.native.request = request
    rig.move()
    assert rig.native.submitted.wait(1)
    worker = periodic_feedback(rig)
    rig.call("cancel")
    result = rig.terminal()
    worker.join(1)
    assert result["state"] == "cancelled" and not result["stop_unconfirmed"]
    assert len(observations) == 2 and rig.native.calls.count((1004, 1)) == 1


def test_simultaneous_rejection_and_lost_fix_both_visible(rig):
    rig.native.feedback["reply"] = packet(1003, 1, ErrorCode=0xA341)
    rig.native.final["Location"] = 1
    rig.move()
    result = rig.terminal()
    assert "0xA341" in result["error"] and "Location=1" in result["error"]
    assert (1004, 1) not in rig.native.calls and result["stop_unconfirmed"]


@pytest.fixture
def ros(rig):
    n, vendor = rig.nodes, rig.native
    n.nav_cmd_pub = Mock()
    n.nav_cmd_pub.get_subscription_count.return_value = 1
    n.robot = SimpleNamespace(count_publishers=lambda topic: int(topic in ("/NAV_CMD", "/MOTION_INFO")))
    vendor.latest_usage_mode = lambda: (time.monotonic(), 1)
    vendor.location["ObsState"] = 0.
    motion = n.values["motion_info"]["data"]
    motion["gait_state"] = {"gait": 0x3002}
    frames, stop, started = [], threading.Event(), threading.Event()
    options = SimpleNamespace(freeze=False, no_motion=False, blocked=False, jump=False, raise_publish=False)

    def publish(velocity):
        frames.append(velocity)
        started.set()
        if options.raise_publish and any(velocity):
            raise RuntimeError("ROS 2 publish failed")

    def sample():
        x = y = yaw = 0.
        while not stop.is_set():
            vx, vy, omega = frames[-1] if frames and not options.blocked else (0., 0., 0.)
            x += (vx * math.cos(yaw) - vy * math.sin(yaw)) * .02
            y += (vx * math.sin(yaw) + vy * math.cos(yaw)) * .02
            yaw += omega * .02
            t = time.monotonic()
            with n.lock:
                n._received_at.update(motion_info=t, hard_estop=t)
                if not options.no_motion:
                    motion.update(vel_x=vx, vel_y=vy, vel_yaw=omega)
                if not options.freeze:
                    n._received_at["odometry"] = t
                    sec, nsec = divmod(time.time_ns(), 10**9)
                    n.values["odometry"] = {
                        "header": {"frame_id": "map", "stamp": {
                            "sec": sec, "nanosec": nsec}},
                        "child_frame_id": "",
                        "pose": {"pose": {
                            "position": {"x": x + int(options.jump), "y": y, "z": 0},
                            "orientation": {"x": 0, "y": 0, "z": math.sin(yaw/2), "w": math.cos(yaw/2)}}}}
            stop.wait(.02)

    n._publish_nav_cmd = publish
    thread = threading.Thread(target=sample, daemon=True)
    thread.start()

    def run(**args):
        reply = rig.call("ros2", **({"x_m": -.1} | args))
        rig.bundle.action_response_sent(reply["action_id"])
        return reply

    try:
        yield SimpleNamespace(**vars(rig), run=run, options=options, frames=frames, started=started)
    finally:
        stop.set()
        thread.join(1)
        assert not vendor.sent
        assert set(vendor.calls) <= {(1007, 1), (2002, 1)}


@pytest.mark.parametrize("fault", ["lost", "occupied", "unknown_obs", "no_reader", "other_writer",
                                   "wrong_mode", "old_mode", "wrong_gait", "charging"])
def test_ros_preflight_and_actual_move_both_block_unsafe_conditions(ros, fault):
    if fault == "lost":
        ros.native.location["Location"] = 1
    elif fault == "occupied":
        ros.native.status = 3
    elif fault == "unknown_obs":
        ros.native.location["ObsState"] = False
    elif fault == "no_reader":
        ros.nodes.nav_cmd_pub.get_subscription_count.return_value = 0
    elif fault == "other_writer":
        ros.nodes.robot.count_publishers = lambda topic: 2
    elif fault == "wrong_mode":
        ros.native.latest_usage_mode = lambda: (time.monotonic(), 0)
    elif fault == "old_mode":
        ros.native.latest_usage_mode = lambda: (time.monotonic() - 5, 1)
    elif fault == "wrong_gait":
        ros.nodes.values["motion_info"]["data"]["gait_state"]["gait"] = 0x1001
    else:
        ros.nodes.values["charge_status"] = {"state": 1, "error_code": 0}
        ros.nodes._received_at["charge_status"] = time.monotonic()
    assert ros.call("check_ros2", x_m=-.1)["state"] == "error"
    ros.run()
    result = ros.terminal()
    assert result["state"] == "error" and not result["command_sent"] and not ros.frames


def test_ros_preflight_with_successful_mode_delta_and_invalid_nested_hes(ros):
    client = m20.BasicServerClient({})
    ros.native.latest_estop = client.latest_estop
    ros.native.latest_usage_mode = client.latest_usage_mode
    client._remember(packet(1002, 6, HES=0))
    client._remember(packet(1002, 6, ErrorCode=0, BasicStatus={"ControlUsageMode": 1}))
    assert ros.call("check_ros2")["state"] == "ok"
    client._remember(packet(1002, 6, HES=1))
    client._remember(packet(1002, 6, BasicStatus={"ErrorCode": 1, "HES": 0}))
    client._remember(packet(1002, 6, ControlUsageMode=1))
    assert ros.call("check_ros2")["state"] == "error"
    for action in ("ros2", "run"):
        with pytest.raises(ValueError, match="硬急停"):
            ros.call(action, x_m=-.1)
    assert not ros.frames and not ros.native.sent


@pytest.mark.parametrize("fault", ["uncertain", "velocity", "stand", "other", "shutdown", "old_motion"])
def test_ros_preflight_obeys_admission(ros, fault):
    n = ros.nodes
    card = n.relativeloco
    if fault == "uncertain":
        card._uncertain = True
    elif fault == "velocity":
        n._motion_command = object()
    elif fault == "stand":
        n._stand_transition = object()
    elif fault == "other":
        card._other_writes = 1
    elif fault == "shutdown":
        n._motion_shutdown = True
    else:
        card._last_write = time.monotonic() + 10
    snapshot = ros.call("status")
    check = ros.call("check_ros2")
    assert check["state"] == "error" and check["command_sent"] is False
    with pytest.raises(ValueError) as error:
        ros.run()
    assert str(error.value) in check["message"]
    assert not ros.frames and ros.call("status") == snapshot


def test_ros_feedback_move_no_native_goal(ros):
    assert ros.call("check_ros2", x_m=-.1)["state"] == "ok"
    assert not ros.frames
    ros.run()
    result = ros.terminal()
    assert result["arrival_verified"] and result["command_sent"] and not result["goal_sent"]
    assert result["target"]["x_m"] == pytest.approx(-.1)
    assert result["distance_m"] <= .015
    assert all(-.1 <= vx < 0 and vy == wz == 0 for vx, vy, wz in ros.frames[:-3])
    assert ros.frames[-3:] == [(0., 0., 0.)] * 3
    assert result["velocity_frames"] == len(ros.frames) - 3
    assert result["translation_observed"] and not result["rotation_observed"]


def test_ros_commands_without_response_do_not_count_as_movement(ros):
    ros.options.blocked = True
    reply = ros.run()
    result = ros.terminal()
    assert result["state"] == "error" and not result["arrival_verified"]
    assert result["action_id"] == reply["action_id"] and result["command_sent"] is True
    assert result["zero_frames"] == 3 and not result["stop_unconfirmed"]
    assert all(v[0] < 0 for v in ros.frames[:-3])
    assert ros.frames[-3:] == [(0., 0., 0.)] * 3
    assert result["velocity_frames"] == len(ros.frames) - 3 > 0
    assert not result["translation_observed"] and not result["rotation_observed"]
    assert result["distance_m"] == pytest.approx(.1)
    assert "未检测到运动反馈" in ros.call("status")["message"]


@pytest.mark.parametrize("x, yaw", [(.004, 0), (0, .25), (-.1, .25), (.004, 90)])
def test_ros_unverifiable_offset_rejected_before_movement(ros, x, yaw):
    with pytest.raises(ValueError, match="反馈"):
        ros.run(x_m=x, yaw_deg=yaw)
    assert ros.call("status")["state"] == "idle"
    assert not ros.frames and not ros.native.calls


def test_ros_admission_rechecked_after_graph_discovery(ros):
    def discover(topic):
        if topic == "/NAV_CMD":
            ros.nodes._motion_command = object()
            return 1
        return int(topic == "/MOTION_INFO")
    ros.nodes.robot.count_publishers = discover
    result = ros.call("check_ros2")
    assert result["state"] == "error" and "底盘" in result["message"]
    assert not ros.frames and ros.call("status")["state"] == "idle"


@pytest.mark.parametrize("fault", ["cancel", "lost", "estop", "freeze", "jump", "no_motion", "write"])
def test_ros_all_exits_send_zero_and_never_resume(ros, fault):
    ros.options.raise_publish = fault == "write"
    ros.options.no_motion = fault == "no_motion"
    ros.run()
    assert ros.started.wait(1)
    if fault == "cancel":
        assert ros.call("cancel")["state"] == "cancelling"
    elif fault == "lost":
        ros.native.location["Location"] = 1
    elif fault == "estop":
        ros.nodes.values["hard_estop"]["value"] = 1
    elif fault in ("freeze", "jump"):
        setattr(ros.options, fault, True)
    result = ros.terminal()
    assert not result["arrival_verified"]
    assert result["state"] == ("cancelled" if fault == "cancel" else "error")
    assert ros.frames[-3:] == [(0., 0., 0.)] * 3
    if fault == "write":
        assert result["command_sent"] is None and result["stop_unconfirmed"]
    if fault == "lost":
        assert "Location=1" in result["error"]


@pytest.mark.parametrize("fault", ["soft_estop", "hard_estop", "mode_changed", "mode_expired"])
def test_ros_graph_read_can_never_mask_a_new_stop(ros, fault):
    checks = 0

    def discover(topic):
        nonlocal checks
        if topic == "/NAV_CMD":
            checks += 1
            if checks == 3:  # after two stationary observations, before the first write
                if fault == "soft_estop":
                    ros.nodes.values["motion_info"]["data"]["motion_state"]["state"] = 2
                elif fault == "mode_changed":
                    ros.native.latest_usage_mode = lambda: (time.monotonic(), 0)
                elif fault == "mode_expired":
                    ros.native.latest_usage_mode = lambda: (time.monotonic() - 5, 1)
                else:
                    ros.nodes.values["hard_estop"]["value"] = 1
            return 1
        return int(topic == "/MOTION_INFO")

    ros.nodes.robot.count_publishers = discover
    ros.run()
    result = ros.terminal()
    assert checks == 3 and result["state"] == "error" and not ros.frames


def test_estop_arriving_on_last_mode_read_blocks_first_frame(ros):
    client = m20.BasicServerClient({})
    client._remember(packet(1002, 6, ControlUsageMode=1, HES=0))
    ros.native.latest_estop = client.latest_estop
    observed = threading.Event()

    def latest_mode():
        if ros.card._lock.locked():
            client._remember(packet(1002, 6, ControlUsageMode=1, HES=1))
            observed.set()
        return client.latest_usage_mode()

    ros.native.latest_usage_mode = latest_mode
    ros.run()
    result = ros.terminal()
    assert observed.is_set() and result["state"] == "error" and "硬急停" in result["error"]
    assert result["command_sent"] is False and not ros.frames


def test_ros_old_source_timestamp_with_recent_receipt(ros):
    ros.options.freeze = True
    time.sleep(.06)
    with ros.nodes.lock:
        ros.nodes.values["odometry"]["header"]["stamp"]["sec"] -= 5
        ros.nodes._received_at["odometry"] = time.monotonic()
    result = ros.call("check_ros2")
    assert result["state"] == "error" and "源时间" in result["message"] and not ros.frames


def test_residual_speed_is_not_stationary(rig):
    rig.nodes.values["motion_info"]["data"]["vel_x"] = .043
    with pytest.raises(ValueError, match="尚未静止"):
        rig.call("ros2", x_m=.1)
    assert not rig.native.calls


def test_ros_cancel_during_admission_has_no_side_effect(ros):
    response = ros.call("ros2", x_m=-.1)
    ros.call("cancel")
    ros.bundle.action_response_sent(response["action_id"])
    assert ros.terminal()["state"] == "cancelled"
    assert not ros.native.calls and not ros.frames


@pytest.mark.parametrize("key,bad,why", [
    ("vel_x", "absent", "缺失"), ("vel_y", None, "无效"), ("vel_yaw", True, "无效"),
    ("vel_x", "0", "无效"), ("vel_y", math.nan, "无效"), ("vel_yaw", math.inf, "无效"),
    ("vel_x", -.043, "尚未静止"), ("vel_y", .01001, "尚未静止"),
    ("vel_yaw", -.011, "尚未静止"),
])
def test_velocity_reason_matches_real_admission_without_sending(rig, key, bad, why):
    n = rig.nodes
    n.config = {"topics": {"motion_info": "/custom/motion"}}
    data = n.values["motion_info"]["data"]
    if bad == "absent":
        del data[key]
    else:
        data[key] = bad
    before = rig.call("status")
    check = rig.call("check_ros2")
    assert check["state"] == "error" and check["command_sent"] is False
    assert all(k in check["message"] for k in (key, why, "/custom/motion", "ms"))
    if why == "尚未静止":
        assert "0.01" in check["error"] and str(bad) in check["error"]
        assert ("rad/s" if key == "vel_yaw" else "m/s") in check["error"]
    for action in ("ros2", "run"):
        with pytest.raises(ValueError, match=key) as exc:
            rig.call(action, x_m=-.1)
        assert why in str(exc.value)
    assert rig.call("status") == before and not rig.native.calls and not rig.native.sent


@pytest.mark.parametrize("fault,why", [
    ("missing", "缺失"), ("stale", "过期"), ("future", "时间"),
    ("nan", "时间"), ("source_old", "源时间"), ("source_future", "源时间"),
    ("bad_stamp", "源时间"),
])
def test_velocity_rejects_unusable_time_before_any_query(rig, fault, why):
    n = rig.nodes
    if fault == "missing":
        del n._received_at["motion_info"]
    elif fault == "stale":
        n._received_at["motion_info"] -= .55  # stale for ROS 2 even if < 1 s
    elif fault == "future":
        n._received_at["motion_info"] += 4
    elif fault == "nan":
        n._received_at["motion_info"] = math.nan
    else:
        sec = int(time.time()) + (5 if fault == "source_future" else -5)
        stamp = {"sec": sec, "nanosec": True if fault == "bad_stamp" else 0}
        n.values["motion_info"]["header"] = {"stamp": stamp}
    result = rig.call("check_ros2")
    assert result["state"] == "error" and not result["command_sent"]
    assert why in result["message"] and "/MOTION_INFO" in result["message"]
    with pytest.raises(ValueError, match=why):
        rig.call("ros2", x_m=-.1)
    assert not rig.native.calls and not rig.native.sent


def test_velocity_preflight_reports_a_fresh_stationary_sample(ros):
    ros.options.no_motion = True
    with ros.nodes.lock:
        ros.nodes.values["motion_info"]["data"].update(vel_x=.0045, vel_y=-.0038, vel_yaw=.008)
    result = ros.call("check_ros2")
    assert result["state"] == "ok" and result["command_sent"] is False
    sample = result["motion_feedback"]
    assert sample["topic"] == "/MOTION_INFO" and 0 <= sample["age_ms"] < 250
    assert sample["vel_x"] == .0045 and sample["vel_y"] == -.0038 and sample["vel_yaw"] == .008
    assert not ros.frames and ros.call("status")["state"] == "idle"


def test_velocity_source_conflict_is_never_a_valid_preflight(ros):
    ros.nodes.config = {"topics": {"motion_info": "/custom/motion"}}
    ros.nodes.robot.count_publishers = lambda t: {"/NAV_CMD": 1, "/custom/motion": 2}.get(t, 0)
    result = ros.call("check_ros2")
    assert result["state"] == "error" and "冲突" in result["error"]
    assert "/custom/motion" in result["error"] and not result["command_sent"]
    assert not ros.frames


@pytest.mark.parametrize("x,yaw,bias", [
    (-.035, 0, (.008, 0., 0.)), (-.035, 0, (-.008, 0., 0.)),
    (-.035, 0, (.0045, -.0038, -.0029)), (0, 3., (0., 0., .008)),
])
def test_velocity_stationary_bias_cannot_verify_motion_even_if_odom_moves(ros, x, yaw, bias):
    ros.options.no_motion = True
    with ros.nodes.lock:
        ros.nodes.values["motion_info"]["data"].update(zip(("vel_x", "vel_y", "vel_yaw"), bias))
    ros.run(x_m=x, yaw_deg=yaw)
    result = ros.terminal()
    assert result["state"] == "error" and "运动反馈" in result["error"]
    assert result["command_sent"] and not result["arrival_verified"]
    assert not result["translation_observed"] and not result["rotation_observed"]
    assert ros.frames[-3:] == [(0., 0., 0.)] * 3


@pytest.mark.parametrize("x,y,yaw", [(.01, 0, 0), (.009, .009, 0), (0, 0, .5), (-.1, 0, .5)])
def test_velocity_rejects_unverifiable_component_before_acceptance(rig, x, y, yaw):
    with pytest.raises(ValueError, match="反馈"):
        rig.call("ros2", x_m=x, y_m=y, yaw_deg=yaw)
    assert not rig.native.calls and rig.call("status")["state"] == "idle"


def test_velocity_soft_estop_cannot_clear_stop_latch(rig):
    rig.card._uncertain = True
    rig.nodes.values["motion_info"]["data"]["motion_state"]["state"] = 2
    timer = threading.Timer(.04, lambda: rig.nodes._received_at.update(motion_info=time.monotonic()))
    timer.start()
    try:
        with pytest.raises(ValueError, match="软急停"):
            rig.call("cancel")
        assert rig.call("status")["stop_unconfirmed"]
    finally:
        timer.join()


@pytest.mark.parametrize("count", [0, 2])
def test_motion_publisher_disappears_or_conflicts_before_first_write(ros, count):
    observations = 0

    def publishers(topic):
        nonlocal observations
        if topic == "/MOTION_INFO":
            observations += 1
            return 1 if observations < 3 else count
        return int(topic == "/NAV_CMD")

    ros.nodes.robot.count_publishers = publishers
    ros.run(x_m=-.025)
    result = ros.terminal()
    assert observations == 3 and not ros.frames
    assert result["state"] == "error" and result["command_sent"] is False
    assert "/MOTION_INFO" in result["error"]


@pytest.mark.parametrize("spike", [False, True])
def test_velocity_needs_continuing_response_even_if_odom_advances(ros, monkeypatch, spike):
    monkeypatch.setattr(relative.RosRelative, "RESPONSE_TIMEOUT", .24, raising=False)
    ros.options.no_motion = not spike
    original = ros.nodes._publish_nav_cmd

    def publish(velocity):
        original(velocity)
        if spike and len(ros.frames) == 2:
            ros.options.no_motion = True
            with ros.nodes.lock:
                ros.nodes.values["motion_info"]["data"]["vel_x"] = 0.

    ros.nodes._publish_nav_cmd = publish
    ros.run(x_m=-.045)
    result = ros.terminal()
    assert result["state"] == "error" and "运动反馈" in result["error"]
    assert result["velocity_frames"] < 10
    assert ros.frames[-3:] == [(0., 0., 0.)] * 3 and not result["arrival_verified"]


def test_ros_second_frame_failure_preserves_first_write(ros):
    original = ros.nodes._publish_nav_cmd

    def publish(velocity):
        if len(ros.frames) == 1 and any(velocity):
            raise RuntimeError("second write")
        original(velocity)

    ros.nodes._publish_nav_cmd = publish
    ros.run()
    result = ros.terminal()
    assert result["command_sent"] is True and result["velocity_frames"] == 1
    assert result["state"] == "error" and result["stop_unconfirmed"]
    assert result["publish_uncertain"] and result["zero_frames"] == 3
    assert ros.frames[-3:] == [(0., 0., 0.)] * 3


@pytest.mark.parametrize("transient", [False, True])
def test_ros_soft_estop_survives_return_to_idle_during_cleanup(ros, transient):
    n = ros.nodes
    original = n._publish_nav_cmd

    def publish(velocity):
        original(velocity)
        if len(ros.frames) == 1:
            if transient:
                data = dict(n.values["motion_info"]["data"])
                for code in (2, 17):
                    m20.M20Nodes._record_stream(n, "motion_info",
                                                {"data": dict(data, motion_state={"state": code})},
                                                time.monotonic())
            else:
                n.values["motion_info"]["data"]["motion_state"]["state"] = 2
        if not any(velocity):
            n.values["motion_info"]["data"]["motion_state"]["state"] = 0

    n._publish_nav_cmd = publish
    ros.run(x_m=-.03)
    result = ros.terminal()
    assert result["state"] == "error" and result["stop_unconfirmed"] and "急停" in result["error"]
    assert result["velocity_frames"] == 1 and ros.frames[-3:] == [(0., 0., 0.)] * 3
    n.values["motion_info"]["data"]["motion_state"]["state"] = 17
    with pytest.raises(ValueError, match="停止未确认"):
        ros.run()
    assert ros.call("cancel")["stop_verified"]
    assert ros.call("status")["stop_unconfirmed"] is False


def test_ros_delayed_stationary_reports_are_not_post_stop_evidence(ros):
    original = ros.nodes._publish_nav_cmd
    frozen_at = []

    def publish(velocity):
        if not any(velocity) and not frozen_at:
            # Both of the first two samples predate the zero writes, but
            # are still far inside the ordinary 250 ms freshness window.
            frozen_at.append(time.time_ns() - 60_000_000)
        original(velocity)

    ros.nodes._publish_nav_cmd = publish
    control = relative.RosRelative(ros.card)
    ready = control._ready

    def delayed():
        if frozen_at:
            sec, ns = divmod(frozen_at[0], 10**9)
            frozen_at[0] += 5_000_000
            with ros.nodes.lock:
                ros.nodes.values["motion_info"]["header"] = {"stamp": {"sec": sec, "nanosec": ns}}
        return ready()

    control._ready = delayed
    with patch.object(relative, "RosRelative", return_value=control):
        ros.run(x_m=-.035)
        result = ros.terminal()
    assert frozen_at and result["state"] == "error" and not result["arrival_verified"]
    assert result["zero_frames"] == 3 and "时间" in result["error"]


@pytest.mark.parametrize("x,y,yaw", [(0., .04, 0.), (0., 0., -5.), (-.06, .03, 6.)])
def test_ros_directional_motion_has_feedback_per_phase(ros, x, y, yaw):
    ros.run(x_m=x, y_m=y, yaw_deg=yaw)
    result = ros.terminal()
    assert result["state"] == "completed" and result["arrival_verified"]
    assert result["translation_observed"] is bool(x or y)
    assert result["rotation_observed"] is bool(yaw)
    assert result["motion_feedback"]["time_source"] == "received"
    assert all(abs(result["motion_feedback"][key]) <= .01 for key in ("vel_x", "vel_y", "vel_yaw"))
    assert all(not (omega and (vx or vy)) for vx, vy, omega in ros.frames)
    assert ros.frames[-3:] == [(0., 0., 0.)] * 3


@pytest.mark.parametrize("command,feedback,expected", [
    ((-.1, 0, 0), (.08, 0, 0), "反向"), ((0, 0, -.1), (0, 0, .02), "反向"),
    ((-.1, 0, 0), (0, .08, 0), False), ((0, 0, .1), (.02, 0, .01), False),
    ((.05, .05, 0), (.009, .009, 0), False), ((0, .1, 0), (0, .03, 0), True),
])
def test_ros_evidence_requires_matching_axis_and_direction(command, feedback, expected):
    if expected == "反向":
        with pytest.raises(ValueError, match=expected):
            relative.RosRelative._matches(command, feedback)
    else:
        assert relative.RosRelative._matches(command, feedback) is expected


def test_ros_soft_estop_on_first_status_aborts_remaining_checks(ros):
    request = ros.native.request

    def trip_after_first_read(*args, **kwargs):
        reply = request(*args, **kwargs)
        ros.nodes.values["motion_info"]["data"]["motion_state"]["state"] = 2
        return reply

    ros.native.request = trip_after_first_read
    result = ros.call("check_ros2")
    assert result["state"] == "error" and "软急停" in result["error"]
    assert ros.native.calls == [(1007, 1)] and not ros.frames


@pytest.mark.parametrize("count", [0, 2])
def test_ros_untrusted_feedback_cannot_unlock_after_write_or_during_manual_check(ros, count):
    def writers(topic):
        if topic == "/MOTION_INFO":
            return count if ros.frames else 1
        return int(topic == "/NAV_CMD")

    ros.nodes.robot.count_publishers = writers
    ros.run()
    result = ros.terminal()
    assert result["state"] == "error" and result["command_sent"]
    assert result["stop_unconfirmed"] and result["zero_frames"] == 3
    with pytest.raises(ValueError, match="/MOTION_INFO"):
        ros.call("cancel")
    assert ros.call("status")["stop_unconfirmed"]
    ros.nodes.robot.count_publishers = lambda t: int(t in ("/MOTION_INFO", "/NAV_CMD"))
    assert ros.call("cancel")["stop_verified"]
    assert len(ros.frames) == 4


def test_source_stamp_loss_cannot_prove_ros_stop(ros):
    n = ros.nodes
    original = n._publish_nav_cmd

    def drop_stamp(velocity):
        original(velocity)
        with n.lock:
            n.values["motion_info"].pop("header", None)

    n._publish_nav_cmd = drop_stamp
    # Introduce stamps during prepare, then remove them at the first command.
    original_odom = relative.RosRelative._odom

    def refresh(controller):
        if not ros.frames:
            sec, ns = divmod(time.time_ns(), 10**9)
            with n.lock:
                n.values["motion_info"]["header"] = {"stamp": {"sec": sec, "nanosec": ns}}
        return original_odom(controller)

    with patch.object(relative.RosRelative, "_odom", refresh):
        ros.run()
        result = ros.terminal()
    assert result["command_sent"] and result["zero_frames"] == 3
    assert result["state"] == "error" and "源时间" in result["error"]
    assert result["stop_unconfirmed"]
    with pytest.raises(ValueError, match="源时间"):
        ros.call("cancel")


def test_native_hard_estop_pulse_between_ros_ticks_aborts_and_latches(ros):
    native = m20.BasicServerClient({})
    native._remember(packet(1002, 6, HES=0, ControlUsageMode=1))
    native.request = ros.native.request
    ros.nodes.native = native
    original = ros.nodes._publish_nav_cmd

    def trip(velocity):
        original(velocity)
        if len(ros.frames) == 1:
            native._remember(packet(1002, 6, BasicStatus={"HES": 1}))
            native._remember(packet(1002, 6, HES=0))

    ros.nodes._publish_nav_cmd = trip
    ros.run(x_m=-.03)
    result = ros.terminal()
    assert result["state"] == "error" and result["stop_unconfirmed"] and "急停" in result["error"]
    assert result["velocity_frames"] == 1 and result["zero_frames"] == 3
    assert ros.call("cancel")["stop_verified"]


@pytest.mark.parametrize("x,yaw", [(.012, 0), (-.1, .7), (0, -.7)])
def test_unverifiable_slow_tail_is_rejected_before_first_write(ros, x, yaw):
    with pytest.raises(ValueError, match="反馈"):
        ros.run(x_m=x, yaw_deg=yaw)
    assert not ros.frames and not ros.native.calls


def test_mixed_move_does_not_resume_translation_after_turn_begins(ros, monkeypatch):
    original = relative.RosRelative._odom

    def drift_after_turn(controller):
        pose, stamp, received = original(controller)
        if any(w for x, y, w in ros.frames):
            pose = dict(pose, x_m=-.02)
        return pose, stamp, received

    monkeypatch.setattr(relative.RosRelative, "_odom", drift_after_turn)
    ros.run(x_m=-.05, yaw_deg=5)
    result = ros.terminal()
    first_turn = next(i for i, (_, _, w) in enumerate(ros.frames) if w)
    assert not any(x or y for x, y, _ in ros.frames[first_turn:])
    assert result["state"] == "error" and "漂移" in result["error"]
    assert result["zero_frames"] == 3


@pytest.mark.parametrize("x,y,yaw", [(.02, 0, 0), (0, 0, math.degrees(.02)), (-.02, .02, 0)])
def test_velocity_minimum_confirmable_target_finishes_with_real_samples(ros, x, y, yaw):
    ros.run(x_m=x, y_m=y, yaw_deg=yaw)
    final = ros.terminal()
    assert final["state"] == "completed" and final["arrival_verified"]
    assert final["zero_frames"] == 3 and not final["stop_unconfirmed"]


@pytest.mark.parametrize("x,yaw", [(-.019999, 0), (0, math.degrees(.019999))])
def test_velocity_immediately_below_minimum_is_never_sent(ros, x, yaw):
    with pytest.raises(ValueError, match="速度反馈"):
        ros.run(x_m=x, yaw_deg=yaw)
    assert not ros.frames and not ros.native.calls


@pytest.mark.parametrize("active", ["missing", "stale", "invalid", "turning"])
def test_feedback_failures_report_only_trustworthy_values(rig, active):
    n = rig.nodes
    data = n.values["motion_info"]["data"]
    if active == "missing":
        del data["vel_x"]
    elif active == "stale":
        n._received_at["motion_info"] -= .4
    elif active == "invalid":
        data["vel_y"] = float("nan")
    else:
        data["vel_yaw"] = -.04
    reply = rig.call("check_ros2")
    assert reply["state"] == "error" and not reply["command_sent"]
    detail = reply["motion_feedback"]
    assert detail["topic"] == "/MOTION_INFO" and detail["still_limit"] == .01
    if active == "missing":
        assert detail["issues"] == {"vel_x": "missing"} and detail["vel_x"] is None
    elif active == "stale":
        assert detail["issues"] == {"sample": "stale"} and detail["age_ms"] >= 400
    elif active == "invalid":
        assert detail["issues"] == {"vel_y": "invalid"} and detail["vel_y"] is None
    else:
        assert detail["issues"] == {"vel_yaw": "moving"} and detail["vel_yaw"] == -.04
    assert not rig.native.calls and not rig.native.sent


def test_native_run_source_conflict_no_goal(rig):
    rig.nodes.robot.count_publishers = lambda topic: 2
    rig.move()
    result = rig.terminal()
    assert "冲突" in result["error"] and result["goal_sent"] is False
    assert not rig.native.calls and not rig.native.sent


@pytest.mark.parametrize("drift", ["position", "yaw", "velocity", "none"])
def test_ros_stop_needs_consecutive_pairs_despite_asynchronous_updates(rig, drift):
    from deep_robotics.lynx_m20.relative_motion import MotionFeedback

    controller = relative.RosRelative(rig.card)
    target = dict(x_m=0., y_m=0., z_m=0., yaw_rad=0.)
    result = {"target": target}
    controller.last_sample = (target, 0, 0.)
    # ODOM can advance twice while MOTION_INFO stays at the same sample.
    # Conversely the wheels can start turning before ODOM catches up.
    def sample(i, vx=0.):
        return MotionFeedback("/MOTION_INFO", i, i, None, 0., 17, 0x3002, (vx, 0., 0.))

    good = dict(target, x_m=.009)
    middle = dict(good, x_m=.020) if drift == "position" else good
    if drift == "yaw":
        middle = dict(good, yaw_rad=.04)
    motion = [sample(2), sample(3, .03) if drift == "velocity" else sample(2), sample(4), sample(5)]
    odom = [(good, 2, 2.), (middle, 2 if drift == "velocity" else 3, 3.), (good, 4, 4.), (good, 5, 5.)]
    controller._ready = Mock(side_effect=motion)
    controller._odom = Mock(side_effect=odom)
    controller.card = SimpleNamespace(_cancel=Mock(), _guard=Mock())
    with patch("deep_robotics.lynx_m20.relative_ros.time") as clock:
        clock.monotonic.return_value = 1.
        clock.time_ns.return_value = 1
        controller._verify(result, 10., dict(position_tolerance=.015, yaw_tolerance_deg=2.))
    assert controller._odom.call_count == (3 if drift == "none" else 4)
    assert result["actual"] == good and result["motion_feedback"]["vel_x"] == 0.


@pytest.mark.parametrize("soc", [None, 0, 19, 20, 21])
def test_power_guard_admission_and_preflight(ros, soc):
    data = {"topic": "/test/bms", "min_soc_percent": soc, "age_ms": 5.}
    ros.nodes.battery_feedback = None if soc is None else lambda **kw: data
    result = ros.call("check_ros2")
    assert result["command_sent"] is False and not ros.frames
    if soc == 21:
        assert result["state"] == "ok" and result["battery_feedback"] == data
        return
    assert result["state"] == "error" and "电量" in result["error"]
    if soc is not None:
        assert "/test/bms" in result["error"] and f"{soc}%" in result["error"]
    for action in ("ros2", "run"):
        with pytest.raises(ValueError, match="电量"):
            ros.call(action, x_m=-.1)
    assert not ros.frames and not ros.native.sent and not ros.native.calls
    assert ros.call("status")["state"] == "idle"


def test_power_guard_native_immediately_before_goal(rig):
    rig.native.pre_send = lambda: setattr(rig.nodes, "battery_feedback", None)
    rig.move()
    final = rig.terminal()
    assert final["state"] == "error" and "电量" in final["error"]
    assert final["goal_sent"] is False and not rig.native.sent
    assert not rig.call("status")["stop_unconfirmed"]


def test_power_guard_ros_loss_while_waiting_for_admission(ros):
    action = ros.call("ros2", x_m=-.1)
    ros.nodes.battery_feedback = None
    ros.bundle.action_response_sent(action["action_id"])
    final = ros.terminal()
    assert final["state"] == "error" and "电量" in final["error"]
    assert not ros.frames and not final["command_sent"] and not ros.call("status")["stop_unconfirmed"]


def test_power_guard_drop_during_control_must_allow_zero_and_reconciliation(ros):
    original = ros.nodes._publish_nav_cmd

    def drop(velocity):
        original(velocity)
        ros.nodes.battery_feedback = None

    ros.nodes._publish_nav_cmd = drop
    ros.run(x_m=-.1)
    final = ros.terminal()
    assert final["state"] == "error" and "电量" in final["error"]
    assert final["velocity_frames"] == 1 and ros.frames[1:] == [(0., 0., 0.)] * 3
    assert not final["arrival_verified"] and not final["stop_unconfirmed"]
    ros.card._uncertain = True
    assert ros.call("cancel")["stop_verified"]
    assert ros.call("status")["stop_unconfirmed"] is False


def test_missing_power_does_not_block_read_only_location_or_stop(rig):
    rig.nodes.battery_feedback = None
    assert rig.call("check")["goal_sent"] is False
    assert rig.native.calls == [(1007, 2)]
    assert rig.call("cancel")["state"] == "idle" and not rig.native.sent


@pytest.mark.parametrize("bad", [True, 21., 101, -5, None, float("nan")])
def test_missing_power_or_impossible_percentage_fails_closed(rig, bad):
    rig.nodes.battery_feedback = lambda: {"min_soc_percent": bad}
    with pytest.raises(ValueError, match="电量反馈无效"):
        rig.call("run", x_m=.2)
    assert not rig.native.sent and not rig.native.calls


@pytest.mark.parametrize("owned", [True, False])
def test_native_low_power_only_cancels_a_confirmed_goal(rig, owned):
    rig.native.feedback.update(reply_state="pending", active_confirmed=owned)
    rig.nodes.battery_feedback = lambda: dict(topic="/BATTERY_DATA", age_ms=5.,
                                              min_soc_percent=20 if rig.native.sent else 61)
    worker = periodic_feedback(rig)
    rig.move()
    final = rig.terminal()
    worker.join(1)
    assert final["state"] == "error" and "20%" in final["error"]
    assert final["goal_sent"] and not final["arrival_verified"]
    assert rig.native.calls.count((1004, 1)) == int(owned)
    assert final["stop_unconfirmed"] is (not owned)


def test_power_discovery_cannot_mask_mode_change_before_first_frame(ros, monkeypatch):
    original = relative.RosRelative._publish
    publishing = False
    change = []

    def begin(controller, *args):
        nonlocal publishing
        publishing = True
        return original(controller, *args)

    def battery(*, cached_only=False):
        if publishing and not cached_only:
            change.append(ros.card._lock.locked())
            ros.native.latest_usage_mode = lambda: (time.monotonic(), 0)
        return dict(topic="/BATTERY_DATA", min_soc_percent=78, age_ms=6.)

    monkeypatch.setattr(relative.RosRelative, "_publish", begin)
    ros.nodes.battery_feedback = battery
    ros.run()
    final = ros.terminal()
    assert not ros.frames and final["command_sent"] is False
    assert change == [False] and "导航模式" in final["error"]
