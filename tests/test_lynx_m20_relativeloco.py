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
            return packet(kind, command, Status=self.status, ErrorCode=0, Value=0)
        if (kind, command) == (1007, 2):
            return packet(kind, command, **(self.final if self.sent else self.pose))
        if (kind, command) == (1004, 1):
            return packet(kind, command, ErrorCode=self.ack)
        raise AssertionError("unexpected vendor command")

    def submit_navigation_goal(self, items, *, before_send):
        self.pre_send()
        before_send()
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
        assert notified.wait(2), call("status")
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
    with patch.object(m20, "M20Nodes", return_value=nodes), patch.object(
        m20, "M20CameraPlugin", return_value=SimpleNamespace(get_tool=lambda: {"name": "camera"})
    ):
        bundle = DriverBundle(m20.build_plugins(cfg, "test", Mock()))
    tools = [t for t in bundle.get_all_tools() if t["name"] == "relativeloco"]
    assert len(tools) == int(enabled is not False)
    if tools:
        assert tools[0]["inputSchema"]["x-completion"]["actions"] == ["run"]
        for action in ("info", "start", "stop", "status", "cancel"):
            bundle.dispatch("relativeloco", {"action": action})
        nodes.native.request.assert_not_called()
        nodes.native.submit_navigation_goal.assert_not_called()
    dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
    assert "relative_pose.py" in dockerfile and "relativeloco.py" in dockerfile


def test_two_canvas_choices_and_no_legacy_movement(rig):
    schema = rig.card.get_tool()["inputSchema"]
    assert schema["x-is-dangerous"] is True
    props = schema["properties"]
    assert set(props) == {"action", "x_m", "y_m", "yaw_deg"}
    assert props["action"]["enum"] == ["run", "cancel"]
    assert [o["title"] for o in props["action"]["oneOf"]] == ["run", "stop"]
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
        before_send()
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
    rig.native.feedback["reply_state"] = "pending"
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
    rig.native.feedback["reply_state"] = "pending"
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
    rig.native.feedback["reply_state"] = "pending"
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
    rig.native.feedback["reply_state"] = "pending"
    rig.native.ack = 1
    rig.move()
    result = rig.terminal()
    assert result["state"] == "error" and result["stop_unconfirmed"]
    assert len(rig.native.sent) == 1 and rig.native.calls.count((1004, 1)) == 1


def test_stop_during_navigation_and_no_restart(rig):
    rig.native.feedback["reply_state"] = "pending"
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
