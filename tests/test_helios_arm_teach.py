import asyncio
from contextlib import asynccontextmanager
import math
from threading import Event

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios.arm_teach import ArmTeach
from rokae.helios.teach_inex import ESTOP, JOINT, PLAN, SYSTEM, TeachSession


class Robot:
    def __init__(self):
        self.angles = {"left": [1.0] * 7, "right": [9.0] * 7}
        self.calls = []
        self.powered = 3
        self.owner = True
        self.drag = False
        self.running = False
        self.finish = Event()
        self.started = Event()
        self.released = Event()
        self.limits = 90
        self.track = {}
        self.reject_start = False

    @asynccontextmanager
    async def connect(self, url, side):
        sock = Wire(self)
        session = TeachSession(sock, side)
        await session.wait_for({JOINT, SYSTEM, PLAN, ESTOP})
        yield session


class Wire:
    def __init__(self, robot):
        self.robot = robot
        self.pending = []

    async def send_json(self, message):
        robot = self.robot
        method, params = message["method"], message["params"]
        robot.calls.append((method, params))
        result = {"status": 0}
        if method == "session/acquire":
            result = {"mine": robot.owner}
        elif method == "robot/get_soft_limits":
            result.update(n=7, q_min_deg=[-robot.limits] * 7, q_max_deg=[robot.limits] * 7)
        elif method == "robot/plan_limits":
            result["max_waypoints"] = 20
        elif method == "robot/set_motion_profile":
            robot.drag = params["profile"] == 5
        elif method == "robot/load_joint_waypoints":
            robot.track = params
        elif method == "robot/start_joint_waypoint_path":
            if robot.reject_start:
                result.update(status=1, reject_reason=12)
            else:
                robot.running = True
                robot.started.set()
        elif method == "robot/stop_motion":
            robot.running = False
        elif method == "session/release":
            robot.released.set()
        self.pending.append({"id": message["id"], "result": result})

    async def receive_json(self, timeout=None):
        if not self.pending:
            await asyncio.sleep(0.001)
            r = self.robot
            if r.running and r.finish.is_set():
                r.running = False
                side = "left" if r.track["part"] == 1 else "right"
                r.angles[side] = r.track["waypoints"][-1]["joints"]
            plan = {"plan_mode": 3 if r.running else 0, "planner_state": int(r.running), "waypoint_idx": 0}
            states = {
                JOINT: {"pos": {"left_arm": list(map(math.radians, r.angles["left"])),
                                "right_arm": list(map(math.radians, r.angles["right"])), "head": [0]*2, "waist": [0]*4}},
                SYSTEM: {"state": 2 if r.running else 1, "powered_mask": r.powered},
                ESTOP: {"estop_active": 0},
                PLAN: {"global_active": int(r.running), "left_arm": plan, "right_arm": plan},
            }
            self.pending.extend({"method": name, "params": data} for name, data in states.items())
        return self.pending.pop(0)


@pytest.fixture
def rig(tmp_path):
    robot = Robot()
    completed, results = Event(), []
    async def callback(result):
        results.append(result)
        completed.set()
    def card():
        return ArmTeach({"state_url": "ws://localhost/ws"}, store_path=tmp_path / "teach.db",
                        connect=robot.connect, completion=callback)
    plugin = card()
    bundle = DriverBundle([plugin])
    def call(action, side="left", **fields):
        return bundle.dispatch("arm_teach", dict(action=action, side=side, **fields))
    yield robot, plugin, call, card, completed, results
    plugin.stop()


def test_schema_and_library(rig):
    robot, plugin, call, card, _, _ = rig
    schema = plugin.get_tool()["inputSchema"]
    assert schema["x-completion"]["actions"] == ["play"]
    assert schema["properties"]["blend_deg"]["default"] == 0
    assert "begin_drag" in schema["x-action-params"]
    call("record_point", name="A")
    call("record_point", side="right", name="A")
    robot.angles["left"] = [12.0] * 7
    call("record_point", name="B")
    call("save_sequence", name="show", point_names='["B","A","B"]')
    with pytest.raises(ValueError):
        call("save_sequence", name="show", point_names='["A","missing"]')
    assert card().store.list("left")["sequences"] == {"show": ["B","A","B"]}
    assert call("preview", side="right", name="A")["points"][0]["joints_deg"] == pytest.approx([9]*7)
    assert call("preview", name="show", kind="sequence")["points"][1]["delta_deg"] == pytest.approx([-11]*7)
    with pytest.raises(ValueError):
        call("delete", name="A")
    call("delete", name="show", kind="sequence")
    call("delete", name="A")
    assert call("list")["points"] == ["B"]
    assert all(method == "robot/get_soft_limits" for method, _ in robot.calls)


def test_drag_keeps_single_arm_and_can_record(rig):
    robot, _, call, _, _, _ = rig
    assert call("begin_drag", side="right")["state"] == "dragging"
    with pytest.raises(ValueError):
        call("record_point", name="wrong")
    call("record_point", side="right", name="R1")
    assert call("end_drag")["state"] == "drag_ended"
    assert [p for m,p in robot.calls if m == "robot/set_motion_profile"] == [
        {"part": 2, "profile": 5}, {"part": 2, "profile": 1}]


@pytest.mark.parametrize("blend", [0, 2])
def test_sequence_play_and_acp(rig, blend):
    robot, _, call, _, completed, results = rig
    call("record_point", name="A")
    robot.angles["left"] = [24] * 7
    call("record_point", name="B")
    robot.angles["left"] = [0] * 7
    call("save_sequence", name="AB", point_names=["A","B"])
    accepted = call("play", kind="sequence", name="AB", blend_deg=blend)
    assert robot.started.wait(2)
    assert [w["blend_deg"] for w in robot.track["waypoints"]] == [blend,0]
    assert robot.track["part"] == 1 and robot.track["speed_scale"] == 0.05
    for _ in range(200):
        if "waypoint_index" in call("status"):
            break
        completed.wait(0.01)
    robot.finish.set()
    assert completed.wait(2)
    assert results[0]["action_id"] == accepted["action_id"]
    assert results[0]["state"] == "completed" and results[0]["max_error_deg"] == pytest.approx(0)
    assert robot.angles["right"] == [9.0] * 7


def test_stop_active_native_path(rig):
    robot, _, call, _, completed, results = rig
    call("record_point", name="P")
    robot.angles["left"] = [0]*7
    call("play", name="P")
    assert robot.started.wait(2)
    with pytest.raises(RuntimeError):
        call("begin_drag", side="right")
    assert call("stop_motion")["state"] == "cancelled"
    assert not robot.running and completed.wait(2)
    assert results[0]["state"] == "cancelled"


@pytest.mark.parametrize("failure", ["power", "owner", "limits", "start"])
def test_declined_motion(rig, failure):
    robot, _, call, _, completed, results = rig
    call("record_point", name="P")
    robot.angles["left"] = [0]*7
    if failure == "power":
        robot.powered = 0
    elif failure == "owner":
        robot.owner = False
    elif failure == "limits":
        robot.limits = 0
    else:
        robot.reject_start = True
    call("play", name="P")
    assert completed.wait(2) and results[0]["state"] == "error"
    assert not robot.started.is_set()
    assert not any("power_on" in m for m,p in robot.calls)
    if failure in ("power","owner","limits"):
        assert not any(m in ("robot/load_joint_waypoints","robot/set_motion_profile","robot/stop_motion") for m,p in robot.calls)


def test_exactly_current_point_finishes_without_starting_path(rig):
    robot, _, call, _, completed, results = rig
    call("record_point", name="here")
    call("play", name="here")
    assert completed.wait(2)
    assert results[0]["already_at_target"] and not robot.started.is_set()
    assert not any(m == "robot/set_motion_profile" for m, _ in robot.calls)


def test_drag_timeout_does_not_fail_the_next_project_start(rig):
    robot, plugin, call, _, _, _ = rig

    def offline(url, side):
        raise TimeoutError("iNex timed out")

    plugin.connect = offline
    failure = call("begin_drag")
    assert failure["state"] == "error" and failure["message"] == "iNex timed out"
    assert call("start") == {"state": "ready"}
    assert call("config") == {"state": "configured"}
    for action in ("end_drag", "stop_motion", "stop"):
        assert call(action)["state"] == "idle"
    assert call("status") == {"state": "idle", "last_operation": failure}
    assert robot.calls == []


def test_start_during_drag_preserves_the_session(rig):
    robot, _, call, _, _, _ = rig
    assert call("begin_drag", side="right")["state"] == "dragging"
    assert call("start") == {"state": "ready"}
    assert call("status")["side"] == "right" and robot.drag
    assert call("end_drag")["state"] == "drag_ended"
