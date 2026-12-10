from contextlib import asynccontextmanager
import asyncio
import io
import json
import math
import sqlite3
import struct
from threading import Event, Lock
import time
from types import SimpleNamespace

import pytest

from common.vendor_runtime import DriverBundle, marked_strings
from rokae.helios.arm_teach import ArmTeach
from rokae.helios.teach_inex import JOINT, PLAN, TOPICS, TeachSession
from rokae.helios.teach_servo import decode_reply, serve, servo_velocity_limits
from rokae.helios.teach_store import TeachStore
from rokae.helios.teach_tracking import SCOPE, ServoTracking
from rokae.helios.trajectory_data import Trajectory, trim_edges
from rokae.helios.trajectory_teach import TrajectoryTeach
from test_helios_arm_teach import Robot, Wire


def pose(value):
    return [value] * 7


def channel_catalog():
    return [{"name": f"state.joint.{side}_arm.jnt_pos_fb_{i}", "id": j*7+i+1}
            for j, side in enumerate(("left", "right")) for i in range(7)]


class SimWire(Wire):
    subscribed = False
    reading = False

    def get_extra_info(self, key):
        return ("127.0.0.1", 8080)

    async def send_json(self, msg):
        if msg["method"] == "robot/start_joint_waypoint_path":
            self.robot.finish.clear()
            self.robot.started_at = time.monotonic()
        if msg["method"] == "subscribe":
            self.subscribed = SCOPE in msg["params"]
            return
        await super().send_json(msg)
        if msg["method"] == "diagnostic/list_channels":
            self.pending[-1]["result"]["channels"] = channel_catalog()
        elif msg["method"] == "diagnostic/get_status":
            self.pending[-1]["result"]["active_ids"] = robot_ids = list(range(1, 15))
            if self.robot.missing_axis:
                robot_ids.remove(3)

    async def receive_json(self, timeout=None):
        if self.reading:
            self.robot.overlapping_reads += 1
            raise RuntimeError("Concurrent call to receive() is not allowed")
        self.reading = True
        try:
            await asyncio.sleep(0)
            return await self._receive_packet(timeout)
        finally:
            self.reading = False

    async def _receive_packet(self, timeout):
        robot = self.robot
        if robot.takeover:
            robot.takeover = False
            return {"method": "session/control", "params": {"mine": False}}
        if robot.running and robot.auto_arrive and time.monotonic() - robot.started_at > 0.04:
            robot.finish.set()
        msg = await super().receive_json(timeout)
        if self.subscribed and msg.get("method") == JOINT:
            stamp = time.monotonic_ns() // 1000
            events = [{"channel_id": j*7+i+1, "value": math.radians(q), "t_us": stamp}
                      for j, side in enumerate(("left", "right")) for i,q in enumerate(robot.angles[side])
                      if not (robot.freeze_axis and robot.servo_side == side and i == 2)]
            self.pending.append({"method": SCOPE, "params": {"events": events}})
        if msg.get("result", {}).get("max_waypoints"):
            msg["result"]["max_waypoints"] = robot.capacity
        if msg.get("method") == PLAN and robot.servo_side:
            msg["params"][robot.servo_side + "_arm"]["plan_mode"] = 4
        return msg


class SimRobot(Robot):
    overlapping_reads = 0
    velocity_limit = 90
    capacity = 20
    takeover = False
    auto_arrive = True
    servo_side = None
    sdk_online = True
    follow_commands = True
    missing_axis = False
    freeze_axis = False
    fail_servo = False
    bad_halt_reply = False

    @asynccontextmanager
    async def connect(self, url, side):
        session = TeachSession(SimWire(self), side)
        await session.wait_for(set(TOPICS))
        yield session

    @asynccontextmanager
    async def servo(self, url, part, snapshot):
        side = {1: "left", 2: "right"}[part]
        self.calls.append(("sdk/preflight", part))
        if not self.sdk_online:
            raise RuntimeError("SDK offline")
        async def command(value, timeout=2):
            self.calls.append(("sdk/command", (time.monotonic(), part, value)))
            if value == "start":
                self.servo_side = side
            elif value in ("halt", "disown"):
                self.servo_side = None
                if value == "halt" and self.bad_halt_reply:
                    raise RuntimeError("robot/halt truncated reply")
            elif self.fail_servo:
                raise RuntimeError("servo disconnected")
            elif self.follow_commands:
                self.angles[side] = value
            return time.monotonic_ns()
        yield SimpleNamespace(command=command, velocity_limits=pose(self.velocity_limit))


@pytest.fixture
def rig(tmp_path):
    robot, gate, finished, results = SimRobot(), Lock(), Event(), []
    async def callback(result):
        results.append(result)
        finished.set()
    opts = dict(connect=robot.connect, completion=callback, store_path=tmp_path / "points.db", motion_gate=gate)
    config = {"state_url": "ws://localhost/ws"}
    card = TrajectoryTeach(config, servo=robot.servo, **opts)
    point = ArmTeach(config, **opts)
    bundle = DriverBundle([point, card])
    def call(action, side="left", name="demo", **kwargs):
        result = bundle.dispatch("trajectory_teach", dict(action=action, side=side, name=name, **kwargs))
        for marked in marked_strings(result):
            bundle.action_response_sent(marked)
        return result
    yield robot, card, bundle, call, finished, results
    bundle.stop_all()
    assert robot.overlapping_reads == 0


def test_trim_slow_interpolation_and_path_reversal():
    frames = [(i, pose(x)) for i, x in enumerate([0, .04, 0, 6, 6, 6, 3, 10, 10, 10])]
    trace = Trajectory(trim_edges(frames))
    assert trace.times == [0, 1, 2, 3, 4, 5]
    assert trace.at(1.5) == trace.at(2.5) == pose(6)
    assert trace.at(3.5) == pose(4.5)
    assert trace.path() == [pose(0), pose(6), pose(3), pose(10)]
    closed = Trajectory(trim_edges([(i, pose(q)) for i,q in enumerate([1,1,2,5,2,1,1])]))
    assert closed.path() == [pose(1), pose(5), pose(1)]
    for samples in [[], [(0, pose(1))], [(0, pose(2)), (1, pose(2.05))]]:
        with pytest.raises(ValueError):
            trim_edges(samples)


def test_store_opens_existing_point_database(tmp_path):
    path = tmp_path / "legacy.db"
    with sqlite3.connect(path) as db:
        db.execute("CREATE TABLE points (side TEXT,name TEXT,angles TEXT, PRIMARY KEY(side,name))")
        db.execute("INSERT INTO points VALUES ('left','A',?)", (json.dumps(pose(1)),))
    sample = [(0, pose(1)), (.2, pose(3))]
    first = TeachStore(path)
    first.save_sequence("left", "AA", ["A", "A"])
    first.save_trajectory("left", "A", sample)
    first.save_trajectory("right", "A", sample)
    store = TeachStore(path)
    with pytest.raises(ValueError):
        store.save_trajectory("left", "A", sample)
    assert store.get("left", "sequence", "AA")[0]["joints_deg"] == pose(1)
    store.delete_trajectory("left", "A")
    assert store.trajectories("left") == [] and store.trajectories("right")[0]["samples"] == 2


def test_record_drag_save_preview_and_gate(rig):
    robot, card, bundle, call, _, _ = rig
    assert [t["name"] for t in bundle.get_all_tools()] == ["point2point_teach", "trajectory_teach"]
    schema = card.get_tool()["inputSchema"]
    assert schema["x-completion"]["actions"] == ["play", "resume"]
    for action in ("start_recording", "play"):
        assert "confirm" in schema["x-action-params"][action]["required"]
        for confirm in (False, 1, "true", None):
            with pytest.raises(ValueError, match="confirm"):
                call(action, confirm=confirm)
    assert not robot.calls
    assert call("start_recording", "right", confirm=True)["state"] == "recording"
    with pytest.raises(RuntimeError):
        bundle.dispatch("point2point_teach", {"action": "begin_drag", "side": "left", "confirm": True})
    for q in (9, 12, 12, 13, 13):
        robot.angles["right"] = pose(q)
        time.sleep(.025)
    saved = call("stop_recording")
    assert saved["state"] == "saved" and saved["start_deg"] == pytest.approx(pose(9))
    assert saved["end_deg"] == pytest.approx(pose(13)) and saved["samples"] >= 4
    assert saved["duration_s"] > 0.03
    assert not robot.drag
    assert [p for m,p in robot.calls if m == "robot/set_motion_profile"] == [
        {"part": 2, "profile": 5}, {"part": 2, "profile": 1}]
    with pytest.raises(ValueError, match="同名"):
        call("start_recording", "right", confirm=True)
    assert call("preview", "right")["within_limits"]
    assert call("list", "left")["trajectories"] == []
    assert call("list", "right")["trajectories"][0]["name"] == "demo"
    assert call("delete", "right")["deleted"] == "demo"
    assert call("list", "right")["trajectories"] == []
    # Interrupt is distinct from a normal end-and-save.
    assert call("start_recording", confirm=True)["state"] == "recording"
    robot.angles["left"] = pose(5)
    time.sleep(.02)
    assert call("stop_motion")["state"] == "cancelled"
    partial, = call("list")["trajectories"]
    assert not partial["complete"] and partial["samples"] > 0
    assert call("preview")["reason"] == "操作已中止"
    bundle.dispatch("point2point_teach", {"action": "begin_drag", "side": "left", "confirm": True})
    with pytest.raises(RuntimeError):
        call("start_recording", "right", confirm=True)
    bundle.dispatch("point2point_teach", {"action": "end_drag"})


@pytest.mark.parametrize("timing", ["recorded", "path"])
def test_one_click_returns_then_plays_and_completes_once(rig, timing):
    robot, card, _, call, done, results = rig
    card.store.save_trajectory("right", "demo", [(0, pose(1)), (.08, pose(3)), (.20, pose(3)), (.28, pose(5))])
    robot.sdk_online = timing == "recorded"
    accepted = call("play", "right", timing=timing, confirm=True, rate="0.5x", speed_pct=12)
    assert done.wait(4) and results[0]["state"] == "completed", results
    assert len(results) == 1 and results[0]["action_id"] == accepted["action_id"]
    loads = [p for m,p in robot.calls if m == "robot/load_joint_waypoints"]
    assert loads[0]["part"] == 2 and loads[0]["waypoints"][0]["joints"] == pose(1)
    assert loads[0]["speed_scale"] == .08
    assert robot.angles["right"] == pytest.approx(pose(5)) and robot.angles["left"] == pose(1)
    if timing == "recorded":
        assert len(loads) == 1
        kinds = [m for m, _ in robot.calls]
        assert kinds.index("sdk/preflight") < kinds.index("robot/start_joint_waypoint_path") < kinds.index("sdk/command")
        commands = [p for m,p in robot.calls if m == "sdk/command"]
        assert commands[0][2] == "start" and commands[-1][2] == "halt"
        assert all(part == 2 for _, part, _ in commands)
        hold = [ts for ts, _, value in commands if value == pose(3)]
        assert hold[-1] - hold[0] >= .19
        assert results[0]["duration_s"] == pytest.approx(.56)
    else:
        assert len(loads) == 2 and loads[1]["speed_scale"] == .12
        assert loads[1]["waypoints"] == [{"joints": pose(5), "blend_deg": 0}]
        assert not any(m.startswith("sdk/") for m,_ in robot.calls)


@pytest.mark.parametrize("failure", ["interior_limit", "sdk", "approach", "stop_approach", "servo", "no_feedback_motion"])
def test_failed_or_cancelled_playback(rig, failure):
    robot, card, _, call, done, results = rig
    middle = 100 if failure == "interior_limit" else 4
    card.store.save_trajectory("left", "demo", [(0, pose(1)), (.05, pose(middle)), (.15, pose(1))])
    robot.angles["left"] = pose(7)
    robot.sdk_online = failure != "sdk"
    robot.reject_start = failure == "approach"
    robot.auto_arrive = failure != "stop_approach"
    robot.follow_commands = failure != "no_feedback_motion"
    robot.fail_servo = failure == "servo"
    call("play", confirm=True)
    if failure == "stop_approach":
        assert robot.started.wait(2)
        call("stop_motion")
    assert done.wait(4), results
    assert results[0]["state"] == ("cancelled" if failure == "stop_approach" else "error")
    if failure not in ("servo", "no_feedback_motion"):
        assert not any(m == "sdk/command" for m,p in robot.calls)
    if failure in ("interior_limit", "sdk"):
        assert not robot.started.is_set()
    assert robot.released.is_set() and robot.servo_side is None


@pytest.mark.parametrize("command", ["eof", "watchdog", "disown", "halt", "invalid"])
def test_native_selected_arm_wire_and_shutdown(monkeypatch, tmp_path, capsys, command):
    from rokae.helios import teach_servo
    wire = SimpleNamespace(FMT_QUERY="<I", FMT_GET_SOFT_REP="<III4x7d7di4x", FMT_HALT="<II",
                           FMT_GET_MOTION_REP="<III4x42di4x", FMT_ROBOT_SET_MODE="<IIQ", FMT_ROBOT_SET_MODE_REP="<IIi", FMT_MOTION_REP="<IIIII",
                           FMT_SERVO_CMD="<QIII4x6d6d7d7d3d", PLAN_MODE_SERVO_J=4, PLAN_SERVO_CMD_J=0)
    calls, packets = [], []
    def rpc(name, data, timeout):
        calls.append((name, data))
        if name == "robot/get_soft_limits":
            return 0, struct.pack(wire.FMT_GET_SOFT_REP, 0,0,7,*pose(-90),*pose(90),0)
        if name == "plan/get_servo_tune":
            return 0, struct.pack("<II7di4x", 0, 0, .1, 1.35, .025, .75, 300, 75, 150, 0)
        if name == "robot/get_motion_limits":
            return 0, struct.pack(wire.FMT_GET_MOTION_REP, 0,0,7,*([2]*42),0)
        if name == "robot/set_mode":
            return 0, struct.pack(wire.FMT_ROBOT_SET_MODE_REP, 0,0,0)
        return 0, struct.pack(wire.FMT_MOTION_REP, 0,0,0,0,0) + bytes(4)
    def publish(channel, data):
        packets.append((channel, data))
        return 0
    client = SimpleNamespace(connect=lambda timeout_ms: 0, disconnect=lambda: None, call_rpc=rpc,
                             spin_once=lambda: None, publish=publish)
    params = tmp_path / "motion_params.yaml"
    params.write_text("left_arm_joint_max_vel_deg_s: [1,1,1,1,1,1,1]\n"
                      "right_arm_joint_max_vel_deg_s: [40,40,70,80,60,60,60]\n")
    values = ["start", pose(5)]
    if command == "invalid":
        values.append(pose(99))
    elif command in ("disown", "halt"):
        values.append(command)
    monkeypatch.setattr(teach_servo.sys, "stdin", io.StringIO("".join(json.dumps(x)+"\n" for x in values)))
    monkeypatch.setattr(teach_servo.select, "select", lambda *args: ([1] if command != "watchdog" or not packets else [], [], []))
    if command in ("watchdog", "invalid"):
        with pytest.raises((TimeoutError, ValueError)):
            serve(client, wire, 2, params)
    else:
        serve(client, wire, 2, params)
    assert json.loads(capsys.readouterr().out.splitlines()[0])["velocity_deg_s"] == [40,40,70,75,60,60,60]
    assert calls[:3] == [("robot/get_soft_limits", struct.pack("<I",2)),
                         ("plan/get_servo_tune", struct.pack("<I",2)),
                         ("robot/set_mode", struct.pack("<IIQ",2,4,0))]
    assert calls[3:] == ([] if command == "disown" else [("robot/halt", struct.pack("<II",2,0))])
    [(topic, buf)] = packets
    decoded = struct.unpack(wire.FMT_SERVO_CMD, buf)
    assert topic == "plan/servo_cmd" and decoded[:4] == (1,2,0,0)
    assert list(decoded[16:23]) == pose(5) and decoded[-3] == .01


def test_path_batches_obey_hardware_limit_and_keep_reversals(rig):
    robot, card, _, call, done, results = rig
    robot.capacity = 2
    positions = [1, 8, -3, 5, -4, 1]
    card.store.save_trajectory("left", "demo", [(i, pose(q)) for i, q in enumerate(positions)])
    call("play", timing="path", confirm=True)
    assert done.wait(4) and results[0]["state"] == "completed", results
    loads = [p["waypoints"] for m,p in robot.calls if m == "robot/load_joint_waypoints"]
    assert [len(batch) for batch in loads] == [2,2,1]
    assert [p["joints"][0] for batch in loads for p in batch] == positions[1:]


@pytest.mark.parametrize("end", ["stop", "takeover", "power"])
def test_interrupt_during_servoj(rig, end):
    robot, card, _, call, done, results = rig
    card.store.save_trajectory("left", "demo", [(0, pose(1)), (1, pose(9))])
    call("play", confirm=True)
    deadline = time.monotonic() + 2
    while call("status")["state"] != "playing":
        assert time.monotonic() < deadline
        time.sleep(.005)
    if end == "stop":
        call("stop_motion")
    elif end == "takeover":
        robot.takeover = True
    else:
        robot.powered = 0
    assert done.wait(2)
    commands = [p[2] for m,p in robot.calls if m == "sdk/command"]
    assert commands[-1] == ("disown" if end == "takeover" else "halt")
    assert results[0]["state"] == ("cancelled" if end == "stop" else "error")
    assert robot.released.is_set() == (end != "takeover")


def test_failed_recording_restores_profile_and_preserves_partial_data(rig):
    robot, card, _, call, _, _ = rig
    call("start_recording", confirm=True)
    robot.angles["left"] = pose(8)
    robot.powered = 0
    assert robot.released.wait(2)
    result = call("status")
    if result["state"] != "idle":
        card.end()
        result = call("status")
    assert result["last_operation"]["state"] == "error"
    assert not robot.drag
    stored, = TeachStore(card.store.path).trajectories("left")
    assert not stored["complete"] and stored["samples"] > 0 and stored["reason"]
    with pytest.raises(ValueError, match="不完整"):
        call("play", confirm=True)
    with pytest.raises(ValueError, match="同名"):
        call("start_recording", confirm=True)
    assert call("delete")["deleted"] == "demo"
    assert not call("list")["trajectories"]

def test_speed_limit_checked_before_approach_and_scaled_by_rate(rig):
    robot, card, _, call, done, results = rig
    robot.velocity_limit = 5
    robot.angles["left"] = pose(0)
    card.store.save_trajectory("left", "demo", [(0, pose(1)), (.2, pose(3))])
    call("play", rate="1x", confirm=True)
    assert done.wait(2) and "J1" in results[-1]["message"]
    assert not robot.started.is_set() and not any(m == "sdk/command" for m,p in robot.calls)
    done.clear()
    call("play", rate="0.5x", confirm=True)
    assert done.wait(2) and results[-1]["state"] == "completed"

@pytest.mark.parametrize("primary_failure", [False, True])
def test_bad_sdk_stop_ack_uses_confirmed_hmi_stop(rig, primary_failure):
    robot, card, _, call, done, results = rig
    robot.bad_halt_reply = True
    robot.fail_servo = primary_failure
    card.store.save_trajectory("left", "demo", [(0, pose(1)), (.15, pose(3))])
    call("play", confirm=True)
    assert done.wait(2)
    assert ("robot/halt", {"part": 1, "brake_level": 0}) in robot.calls
    if primary_failure:
        assert results[0]["state"] == "error" and "servo disconnected" in results[0]["message"]
    else:
        assert results[0]["state"] == "completed"


@pytest.mark.parametrize("payload", [b"", bytes(16), bytes(19)])
def test_short_native_motion_reply_is_not_a_stop_ack(payload):
    with pytest.raises(RuntimeError, match="robot/halt"):
        decode_reply("robot/halt", "<IIIII", payload)


def test_extended_halt_reply_preserves_rejection():
    reply = struct.pack("<IIIII", 4, 1, 1, 9, 0) + bytes(8)
    assert decode_reply("robot/halt", "<IIIII", reply)[2:4] == (1, 9)


@pytest.mark.parametrize("axes", ["[40,40]", "[40,40,70,75,60,60,0]", "[true,40,70,75,60,60,60]",
                                  "[.nan,40,70,75,60,60,60]"])
def test_invalid_servo_axis_config_fails_closed(tmp_path, axes):
    config = tmp_path / "motion_params.yaml"
    config.write_text(f"left_arm_joint_max_vel_deg_s: {axes}")
    tune = struct.pack("<II7di4x", 0, 0, .1, 1.35, .025, .75, 300, 75, 150, 0)
    with pytest.raises(ValueError, match="left_arm_joint_max_vel"):
        servo_velocity_limits(config, 1, tune)

def test_tracking_matches_each_sample_to_held_target_and_checks_transients():
    fb = ServoTracking("right", channel_catalog(), range(1, 15))
    fb.begin()
    fb.sent(1_000_000_000, pose(10))
    fb.sent(1_050_000_000, pose(20))
    def samples(stamp, angle):
        return [{"channel_id": i, "t_us": stamp, "value": math.radians(angle)} for i in range(8, 15)]
    # Both samples arrive together, with different sample times and held targets.
    fb.ingest(samples(1_020_000, 5) + samples(1_060_000, 20), 1.16)
    assert fb.position(1.16)[1] == pytest.approx(pose(20))
    # An individually bad sample must still trip even if a newer good one arrived.
    fb.ingest([{"channel_id": 11, "t_us": 1_070_000, "value": math.radians(14.9)}]
              + samples(1_080_000, 20), 1.17)
    with pytest.raises(RuntimeError, match="J4.*5.10°.*1070000"):
        fb.position(1.17)


def test_tracking_repeated_packet_cannot_keep_a_missing_axis_fresh():
    fb = ServoTracking("left", channel_catalog(), range(1, 15))
    events = [{"channel_id": i, "t_us": 1_000_000, "value": 0} for i in range(1, 8)]
    fb.ingest(events, 1.01)
    fb.position(1.02)
    fb.begin()
    fb.ingest(events, 1.18)
    fb.ingest([dict(e,t_us=1_195_000) for e in events if e["channel_id"] != 3], 1.20)
    with pytest.raises(TimeoutError, match="J3.*过期"):
        fb.position(1.201)


@pytest.mark.parametrize("stamp", [999_000, 1_100_000, 0])
def test_tracking_rejects_invalid_device_clock(stamp):
    fb = ServoTracking("left", channel_catalog(), range(1, 15))
    fb.ingest([{"channel_id": 1, "t_us": 1_000_000, "value": 0}], 1.01)
    fb.ingest([{"channel_id": 1, "t_us": stamp, "value": 0}], 1.02)
    with pytest.raises(RuntimeError, match="J1"):
        fb.position(1.03)


@pytest.mark.parametrize("failure", ["missing", "stale"])
def test_scope_failure_before_approach_or_during_play(rig, failure):
    robot, card, _, call, done, results = rig
    robot.missing_axis = failure == "missing"
    robot.freeze_axis = failure == "stale"
    robot.angles["left"] = pose(0)
    card.store.save_trajectory("left", "demo", [(0, pose(1)), (1, pose(8))])
    call("play", confirm=True)
    assert done.wait(3) and results[0]["state"] == "error"
    if failure == "missing":
        assert "jnt_pos_fb_2" in results[0]["message"]
        assert not robot.started.is_set()
    else:
        assert "J3" in results[0]["message"] and "过期" in results[0]["message"]
        assert [v[2] for k, v in robot.calls if k == "sdk/command"][-1] == "halt"


@pytest.mark.parametrize("moved", [False, True])
def test_live_rate_and_resume_from_paused_sample(rig, moved):
    robot, card, bundle, call, done, results = rig
    card.store.save_trajectory("left", "demo", [(0, pose(1)), (1.4, pose(8))])
    started = call("play", confirm=True)
    deadline = time.monotonic() + 2
    while call("status")["state"] != "playing":
        assert time.monotonic() < deadline
        time.sleep(.005)
    with pytest.raises(ValueError, match="confirm"):
        call("set_rate", rate="2x")
    assert call("set_rate", rate="1.5x", confirm=True)["rate"] == "1.5x"
    time.sleep(.08)
    paused = call("pause")
    assert paused["state"] == "paused" and 0 < paused["position_s"] < 1.4
    assert results == [dict(paused, state="cancelled", reason="paused")]
    assert robot.servo_side is None
    with pytest.raises(RuntimeError):
        bundle.dispatch("point2point_teach", dict(action="begin_drag", side="left", confirm=True))
    assert call("set_rate", rate="2x", confirm=True)["state"] == "paused"
    split = len(robot.calls)
    if moved:
        robot.angles["left"] = pose(20)
    done.clear()
    resumed = call("resume", confirm=True)
    assert resumed["action_id"] != started["action_id"]
    assert done.wait(3)
    commands = [v[2] for k,v in robot.calls[split:] if k == "sdk/command"]
    assert not any(k == "robot/start_joint_waypoint_path" for k,_ in robot.calls[split:])
    if moved:
        assert results[-1]["state"] == "error" and not commands
    else:
        assert results[-1]["state"] == "completed"
        assert commands[1] == pytest.approx(pose(1 + 5 * paused["position_s"]), abs=.001)


def test_draft_after_process_interruption_is_readable(tmp_path):
    import subprocess
    import sys
    database = tmp_path / "points.db"
    script = """
import os,sys,time
from rokae.helios.teach_store import TeachStore
store = TeachStore(sys.argv[1])
with store.buffered_recording('left','take') as append:
    append(20., [1]*7)
    append(21., [3]*7)
    deadline = time.monotonic() + 3
    while True:
        partial = store.partial_summary('left','take')
        if partial and partial['samples'] == 2:
            break
        assert time.monotonic() < deadline
        time.sleep(.01)
    os._exit(0)
"""
    subprocess.run([sys.executable, "-c", script, str(database)], check=True)
    stored = TeachStore(database)
    preview = stored.partial_summary("left", "take")
    assert preview["complete"] is False and preview["samples"] == 2
    assert preview["end_deg"] == pose(3) and preview["duration_s"] == 1
    with pytest.raises(ValueError, match="不完整"):
        stored.trajectory("left", "take")


def test_rate_request_over_limit_keeps_previous_rate_and_stop_clears_pause(rig):
    robot, card, bundle, call, _, _ = rig
    robot.velocity_limit = 6
    card.store.save_trajectory("left", "demo", [(0, pose(1)), (1.6, pose(9))])
    call("play", confirm=True)
    deadline = time.monotonic() + 2
    while call("status")["state"] != "playing":
        assert time.monotonic() < deadline
        time.sleep(.005)
    with pytest.raises(ValueError, match="上限"):
        call("set_rate", confirm=True, rate="2x")
    assert call("status")["rate"] == "1x"
    assert call("pause")["state"] == "paused"
    assert call("stop_motion")["state"] == "cancelled"
    with pytest.raises(ValueError, match="暂停"):
        call("resume", confirm=True)
    assert bundle.dispatch("point2point_teach", dict(action="begin_drag", side="left", confirm=True))["state"] == "dragging"


def test_recording_uses_device_time_with_bursts_and_staggered_axes():
    from rokae.helios.teach_tracking import RecordingFrames
    frames = []
    recording = RecordingFrames(1.0, lambda t, q: frames.append((t, q)))
    tracking = ServoTracking("left", channel_catalog(), list(range(1, 8)))
    tracking.recording = recording
    # Three device samples arrive in one packet. Each axis has its own clock sample.
    events = [{"channel_id": axis+1, "t_us": us+axis*1000,
               "value": math.radians(30*((us+axis*1000)/1e6-1))}
              for axis in range(7) for us in (1000000, 1100000, 1200000)]
    tracking.ingest(events, 1.22)
    assert tracking.error is None
    assert [t for t,_ in frames] == pytest.approx([1.1, 1.2])
    assert frames[0][1] == pytest.approx(pose(3))
    recorded = Trajectory([(t-frames[0][0], q) for t,q in frames])
    assert recorded.peak_speed() == pytest.approx(pose(30))


def test_recording_missing_axis_refuses_before_drag(rig):
    robot, _, _, call, _, _ = rig
    robot.missing_axis = True
    result = call("start_recording", confirm=True)
    assert result["state"] == "error" and "jnt_pos_fb_2" in result["message"]
    assert not any(m == "robot/set_motion_profile" for m, _ in robot.calls)
    assert not call("list")["trajectories"]


def test_recording_gap_preserves_per_axis_gap_guard():
    from rokae.helios.teach_tracking import RecordingFrames
    recorder = RecordingFrames(1.0, lambda *_: None)
    for axis in range(7):
        recorder.ingest(axis, 1.1, 3., 1.2)
    with pytest.raises(ValueError, match="J3"):
        recorder.ingest(2, 2.11, 3., 2.12)


def test_servo_feedback_releases_socket_before_stop_verification():
    async def run():
        robot = SimRobot()
        wire = SimWire(robot)
        session = TeachSession(wire, "left")
        receiving = asyncio.Event()
        cancelled = asyncio.Event()

        async def pending_packet(timeout):
            receiving.set()
            try:
                await asyncio.Future()
            finally:
                cancelled.set()

        wire._receive_packet = pending_packet
        session.tracking = SimpleNamespace(position=lambda now: (now, pose(1)))
        session.state[PLAN] = {session.group: {"plan_mode": 4}}
        async with session.servo_feedback() as read_cached:
            await asyncio.wait_for(receiving.wait(), 1)
            now = time.monotonic()
            session.received.update(dict.fromkeys(TOPICS, now))
            assert read_cached(now) == (now, pose(1), True)
            assert wire.reading
        assert cancelled.is_set() and not wire.reading
        del wire._receive_packet
        # Shutdown RPCs can receive replies on the same connection.
        await session.profile(1)
        assert robot.overlapping_reads == 0

    asyncio.run(run())


def test_servo_child_keeps_json_replies_separate_from_sdk_logs(tmp_path):
    import subprocess
    import sys

    # A startup failure runs the actual child entry point without connecting to an arm.
    (tmp_path / "inex.py").write_text(
        "import sys\n"
        "print('\\x1b[31mSDK startup\\x1b[0m')\n"
        "print('diagnostic:' + 'x' * 10000, file=sys.stderr)\n"
        "raise RuntimeError('error:' + 'y' * 10000)\n"
    )
    script = """
import runpy, sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, sys.argv[1])
sys.argv = ['teach_servo.py', '1', '127.0.0.1']
with patch.object(Path, 'read_text', return_value='simulated-machine-id'):
    runpy.run_module('rokae.helios.teach_servo', run_name='__main__')
"""
    child = subprocess.run([sys.executable, "-u", "-c", script, str(tmp_path)],
                           capture_output=True, text=True, timeout=5)
    assert child.returncode == 1
    assert json.loads(child.stdout) == {"error": "error:" + "y" * 10000}
    startup, diagnostic = child.stderr.splitlines()
    assert startup == "SDK startup"
    assert diagnostic.startswith("diagnostic:") and "[truncated " in diagnostic


def test_servo_records_published_ns_after_publish_completes(monkeypatch, tmp_path):
    from rokae.helios import teach_servo

    wire = SimpleNamespace(
        FMT_QUERY="<I", FMT_GET_SOFT_REP="<III4x7d7di4x", FMT_HALT="<II",
        FMT_ROBOT_SET_MODE="<IIQ", FMT_ROBOT_SET_MODE_REP="<IIi", FMT_MOTION_REP="<IIIII",
        FMT_SERVO_CMD="<QIII4x6d6d7d7d3d", PLAN_MODE_SERVO_J=4, PLAN_SERVO_CMD_J=0,
    )
    params = tmp_path / "motion_params.yaml"
    params.write_text("right_arm_joint_max_vel_deg_s: [40,40,70,80,60,60,60]\n")
    clock = [1_000_000_000]
    monkeypatch.setattr(teach_servo.time, "monotonic_ns", lambda: clock[0])
    monkeypatch.setattr(teach_servo.time, "sleep", lambda _: None)
    monkeypatch.setattr(teach_servo.select, "select", lambda *args: ([1], [], []))

    def run_serve(commands, publish_rc, calls, lines):
        def rpc(name, data, timeout):
            calls.append((name, data))
            if name == "robot/get_soft_limits":
                return 0, struct.pack(wire.FMT_GET_SOFT_REP, 0, 0, 7, *pose(-90), *pose(90), 0)
            if name == "plan/get_servo_tune":
                return 0, struct.pack("<II7di4x", 0, 0, .1, 1.35, .025, .75, 300, 75, 150, 0)
            if name == "robot/set_mode":
                return 0, struct.pack(wire.FMT_ROBOT_SET_MODE_REP, 0, 0, 0)
            return 0, struct.pack(wire.FMT_MOTION_REP, 0, 0, 0, 0, 0) + bytes(4)

        def publish(_channel, _data):
            clock[0] += 35_000_000
            return publish_rc

        client = SimpleNamespace(connect=lambda timeout_ms: 0, disconnect=lambda: None,
                                 call_rpc=rpc, spin_once=lambda: None, publish=publish)
        monkeypatch.setattr(teach_servo.sys, "stdin",
                            io.StringIO("".join(json.dumps(x) + "\n" for x in commands)))
        out = io.StringIO()
        try:
            serve(client, wire, 2, params, reply_stream=out)
        finally:
            lines.extend(json.loads(line) for line in out.getvalue().splitlines())

    ok_calls, ok_lines = [], []
    run_serve(["start", pose(5), "halt"], 0, ok_calls, ok_lines)
    acks = {entry["ack"]: entry for entry in ok_lines if "ack" in entry}
    assert acks[2] == {"ack": 2, "published_ns": 1_035_000_000}

    fail_calls, fail_lines = [], []
    with pytest.raises(RuntimeError, match="ServoJ 目标发布失败"):
        run_serve(["start", pose(5)], 1, fail_calls, fail_lines)
    assert ("robot/halt", struct.pack("<II", 2, 0)) in fail_calls
    assert all(entry.get("ack") != 2 for entry in fail_lines)
