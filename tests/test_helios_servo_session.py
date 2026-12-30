"""No sockets or SDK. Exercise the real teaching parser, tracker and worker."""

import asyncio
from contextlib import asynccontextmanager
import math
import struct
from threading import Event
import time
from types import SimpleNamespace

import pytest

from rokae.helios import servo_session as live
from rokae.helios.teach_inex import JOINT, PLAN, SYSTEM, TOPICS, TeachSession
import test_helios_trajectory_teach as replay
from test_helios_trajectory_teach import SimRobot, SimWire, pose, run_servo_serve


class Wire(SimWire):
    async def send_json(self, msg):
        await super().send_json(msg)
        if msg["method"] == "session/status":
            self.pending[-1]["result"]["mine"] = (self.robot.stuck_lease if self.robot.released.is_set()
                                                   else self.robot.owner)
        if msg["method"] == "session/heartbeat" and self.robot.bad_heartbeat:
            self.pending[-1]["result"]["ok"] = False

    async def _receive_packet(self, timeout):
        if self.robot.calls and self.robot.calls[-1][0] == "session/acquire" and self.robot.lost_acquire:
            raise TimeoutError("lost acquire ACK")
        if self.robot.calls and self.robot.calls[-1][0] == "session/release":
            self.robot.release_timeout = timeout
            if self.robot.lost_release:
                raise TimeoutError("lost release ACK")
        msg = await super()._receive_packet(timeout)
        method, data = msg.get("method"), msg.get("params")
        if method == SYSTEM:
            data.update(profile=1, robot_mode=3)
        elif method == PLAN:
            for side in ("left", "right", "body"):
                key = side if side == "body" else side + "_arm"
                data[key] = {"plan_mode": 4 if self.robot.servo_side == side else 0,
                             "planner_state": 0, "last_fault": 0}
        elif method == JOINT:
            data["vel"] = {side + "_arm": pose(0) for side in ("left", "right")}
        return msg


class Robot(SimRobot):
    stuck_lease = stuck_mode = lost_acquire = lost_release = bad_heartbeat = False
    on_start = None
    plan_modes = [4, 0]

    @asynccontextmanager
    async def connect(self, url, side):
        current = TeachSession(Wire(self), side)
        await current.wait_for(set(TOPICS))
        yield current

    @asynccontextmanager
    async def servo(self, url, part, snapshot):
        self.velocity_limits = pose(30)
        self.part = part
        yield self

    async def command(self, packet, timeout=2):
        cmd = packet["command"] if isinstance(packet, dict) else packet
        self.calls.append(("sdk", cmd))
        if cmd == "start":
            self.servo_side = {1: "left", 2: "right"}[self.part]
            if self.on_start:
                self.on_start()
        elif cmd == "idle" and not self.stuck_mode:
            self.servo_side = None
        elif cmd == "halt" and self.bad_halt_reply:
            self.halt_timeout = timeout
            raise TimeoutError("lost halt ACK")
        elif isinstance(cmd, list):
            assert packet["deadline_ns"] > time.monotonic_ns()
            self.angles[self.servo_side] = cmd
            return time.monotonic_ns()

    @property
    def commands(self):
        return [cmd for key, cmd in self.calls if key == "sdk"]


@pytest.fixture
def rig(monkeypatch):
    robot, status = Robot(), {}
    monkeypatch.setattr(live, "connection", robot.connect)
    monkeypatch.setattr(live, "native_servo", robot.servo)
    limits = {"lower": pose(-1), "upper": pose(1), "max_velocity": pose(0.2),
              "max_delta_per_step": pose(0.002)}
    return robot, status, limits


def deadline():
    return time.monotonic_ns() + 150_000_000


@pytest.mark.parametrize("side", ["left", "right"])
def test_live_session(rig, side):
    robot, status, limits = rig

    async def run():
        async with live.servo_session("fake", side, limits, status.update) as session:
            assert not robot.commands and status["lease_owned"]
            initial = session.measured()
            target = [v + 0.001 for v in initial]
            assert await session.send(target, deadline()) == initial  # Mode not yet observed.
            until = time.monotonic() + 0.5
            while not session.in_mode:
                assert time.monotonic() < until
                await asyncio.sleep(0.001)
            assert await session.send(target, deadline()) == tuple(target)
            assert robot.commands[2] == pytest.approx(list(map(math.degrees, target)))

    asyncio.run(run())
    assert robot.part == {"left": 1, "right": 2}[side]
    assert robot.commands[0] == "start" and robot.commands[-2:] == ["halt", "idle"]
    assert robot.overlapping_reads == 0
    assert ("session/acquire", {"name": "Motus Helios Arm Servo", "force": False}) in robot.calls
    assert 11 < robot.release_timeout <= 12
    assert status == dict(lease_owned=False, release_confirmed=True, stop_confirmed=True, mode_exit_confirmed=True)


@pytest.mark.parametrize("failure", ["busy", "limit", "speed", "missing_axis", "expired", "missing_idle",
                                     "encoder", "heartbeat"])
def test_refused_before_motion(rig, failure):
    robot, status, limits = rig
    robot.owner = failure != "busy"
    robot.missing_axis = failure == "missing_axis"
    robot.bad_heartbeat = failure == "heartbeat"
    if failure == "limit":
        limits["lower"][6] = -2
    if failure == "speed":
        limits["max_velocity"][0] = 1
    if failure == "missing_idle":
        robot.plan_modes = [4, None]
    if failure == "encoder":
        robot.angles["left"][5] = 65  # HMI permits 90 degrees, model permits one radian.

    async def run():
        async with live.servo_session("fake", "left", limits, status.update) as session:
            assert failure == "expired"
            await session.send(pose(0), time.monotonic_ns() - 1)

    with pytest.raises((RuntimeError, ValueError, TimeoutError)):
        asyncio.run(run())
    assert not robot.commands and status["stop_confirmed"] is None
    assert robot.released.is_set() == (failure != "busy")


@pytest.mark.parametrize("mine,lost_release", [(True, False), (True, True), (False, False), (None, False)])
def test_lost_acquire_ack_never_retries_or_starts_motion(rig, mine, lost_release):
    robot, status, limits = rig
    robot.lost_acquire, robot.owner, robot.lost_release = True, mine, lost_release

    async def run():
        async with live.servo_session("fake", "left", limits, status.update):
            pytest.fail("an uncertain acquisition cannot authorize motion")

    with pytest.raises(TimeoutError, match="lost acquire ACK"):
        asyncio.run(run())
    calls = [name for name, _ in robot.calls]
    assert calls[:2] == ["session/acquire", "session/status"] and calls.count("session/acquire") == 1
    assert calls.count("session/release") == int(mine is True)
    assert not robot.commands and status["stop_confirmed"] is None
    if mine is None or lost_release:
        assert status["lease_owned"] is None and status["release_confirmed"] is False
    else:
        assert status["lease_owned"] is False and status["release_confirmed"] is (True if mine else None)


@pytest.mark.parametrize("lost_release", [False, True])
def test_pause_while_sdk_is_preparing(rig, monkeypatch, lost_release):
    robot, status, limits = rig
    robot.lost_release = lost_release
    cancel = Event()

    @asynccontextmanager
    async def blocked_worker(*_):
        cancel.set()
        await asyncio.sleep(30)
        yield robot

    monkeypatch.setattr(live, "native_servo", blocked_worker)

    async def run():
        async with live.servo_session("fake", "left", limits, status.update, cancelled=cancel) as session:
            assert session is None

    if lost_release:
        with pytest.raises(TimeoutError, match="lost release ACK"):
            asyncio.run(asyncio.wait_for(run(), 2))
    else:
        asyncio.run(asyncio.wait_for(run(), 2))
    assert not robot.commands and robot.released.is_set()
    assert status == dict(lease_owned=None if lost_release else False, release_confirmed=not lost_release,
                          stop_confirmed=None, mode_exit_confirmed=None)


@pytest.mark.parametrize("failure", ["cancel", "lost_lease", "lost_ack", "stuck_mode", "stuck_lease", "tracking"])
def test_interrupt_and_cleanup(rig, failure):
    robot, status, limits = rig
    cancel = Event()
    if failure == "cancel":
        robot.on_start = cancel.set
    robot.bad_halt_reply = failure == "lost_ack"
    robot.stuck_mode = failure == "stuck_mode"
    robot.stuck_lease = failure == "stuck_lease"

    async def run():
        async with live.servo_session("fake", "left", limits, status.update) as session:
            applied = await session.send(session.measured(), deadline(), cancelled=cancel)
            if failure == "cancel":
                assert applied is None and robot.commands == ["start"]
            if failure == "lost_lease":
                robot.takeover = True
                await asyncio.wait_for(asyncio.shield(session.reader), 0.5)
            if failure == "tracking":
                session.hmi.tracking.times[2] -= 1
                await session.send(pose(0), deadline())

    if failure in ("cancel", "lost_ack"):
        asyncio.run(run())
        assert status["mode_exit_confirmed"] and status["stop_confirmed"]
        if failure == "lost_ack":
            assert robot.halt_timeout == 0.25
            assert ("robot/halt", {"part": 1, "brake_level": 0}) in robot.calls
    else:
        with pytest.raises((RuntimeError, TimeoutError)):
            asyncio.run(run())
    if failure == "lost_lease":
        assert robot.commands[-1] == "disown" and not robot.released.is_set()
        assert not status["stop_confirmed"] and not status["release_confirmed"]
    elif failure == "stuck_mode":
        assert status["stop_confirmed"] and not status["mode_exit_confirmed"]
        assert status["release_confirmed"] and robot.released.is_set()
    elif failure == "stuck_lease":
        assert status["lease_owned"] is None and not status["release_confirmed"]
    elif failure == "tracking":
        assert len([cmd for cmd in robot.commands if isinstance(cmd, list)]) == 1
        assert status["stop_confirmed"] and status["release_confirmed"]


def test_native_worker_rechecks_queued_deadline(monkeypatch, tmp_path):
    commands = [{"command": "start", "deadline_ns": 1_100_000_000},
                {"command": pose(1), "deadline_ns": 1_100_000_000},
                {"command": pose(2), "deadline_ns": 1_010_000_000}]
    _, calls, packets, _ = run_servo_serve(monkeypatch, tmp_path, commands, publish_delay_ns=10_000_000,
                                          expect={"expected_exception": TimeoutError})
    assert len(packets) == 1
    assert calls[-1] == ("robot/halt", struct.pack("<II", 2, 0))


def test_native_worker_idle_after_halt(monkeypatch, tmp_path):
    monkeypatch.setattr(replay, "SimpleNamespace", lambda **kw: SimpleNamespace(PLAN_MODE_IDLE=0, **kw))
    _, calls, packets, stream = run_servo_serve(monkeypatch, tmp_path, ["start", "halt", "idle"])
    assert stream[0]["plan_modes"] == [4, 0] and not packets
    assert calls[-2:] == [("robot/halt", struct.pack("<II", 2, 0)),
                          ("robot/set_mode", struct.pack("<IIQ", 2, 0, 0))]
