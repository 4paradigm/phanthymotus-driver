import asyncio
from collections import deque
import json
import math
import time
from unittest.mock import AsyncMock, Mock

import pytest
from aiohttp import web

from rokae.helios import joint_controller
from rokae.helios.joint_controller import ESTOP, JOINT, PLAN, SYSTEM, InexJointController, InexSession
from rokae.helios.joint_move import MotionNotSubmitted


class Socket:
    def __init__(self, group):
        self.group = group
        self.sent = []
        self.reply = None
        self.frames = []
        self.planner = 0
        self.position = 0
        self.speeds = deque()
        self.speed = 0
        self.frame_interval = 0
        self.cancel_rejected = False
        self.lease_lost = False
        self.busy_after_load = False
        self.global_active = 0
        self.halt_reply = None
        self.lease_status = {"mine": True}

    async def send_json(self, request):
        self.sent.append((request["method"], request["params"]))
        method = request["method"]
        result = {"status": 0}
        if method == "session/heartbeat":
            result = {"ok": True}
        elif method == "session/status":
            result = self.lease_status
        elif method == "robot/get_soft_limits":
            result.update(n=7, q_min_deg=[-90] * 7, q_max_deg=[90] * 7)
        elif method in ("robot/start_joint_waypoint_path", "robot/resume_joint_waypoint_path"):
            self.planner = 1
            result["motion_active"] = 1
        elif method == "robot/halt":
            self.planner = 0
            if self.halt_reply is not None:
                result = self.halt_reply
        elif method == "robot/load_joint_waypoints" and self.busy_after_load:
            self.global_active = 1
        elif method == "plan/cancel" and not self.cancel_rejected:
            self.global_active = 0
        elif method == "plan/cancel" and self.cancel_rejected:
            result.update(status=1, reject_reason=5)
        self.reply = {"id": request["id"], "result": result}

    async def receive_json(self, timeout):
        if self.lease_lost:
            self.lease_lost = False
            return {"method": "session/control", "params": {"mine": False}}
        if self.reply is not None:
            reply, self.reply = self.reply, None
            return reply
        if not self.frames:
            if self.frame_interval:
                await asyncio.sleep(self.frame_interval)
            speed = self.speeds.popleft() if self.speeds else self.speed
            self.frames = [
                (SYSTEM, {"state": 1 + self.planner, "powered_mask": 3}),
                (PLAN, {"global_active": self.planner or self.global_active,
                        self.group: {"planner_state": self.planner, "plan_mode": 3}}),
                (ESTOP, {"estop_active": 0}),
                (JOINT, {"pos": {self.group: [math.radians(self.position)] * 7},
                         "vel": {self.group: [0] * 4 + [math.radians(speed)] + [0] * 2}}),
            ]
        method, params = self.frames.pop(0)
        return {"method": method, "params": params}


def session(side):
    adapter = InexSession(side)
    adapter.owned = True
    adapter.lease_renewed_at = time.monotonic()
    adapter.socket = Socket(adapter.group)
    return adapter, adapter.socket


def test_startup_velocity_spike_restarts_consecutive_sample_count():
    async def check():
        adapter, ws = session("left")
        ws.speeds.extend((0, 0, -0.12, 0, 0, 0))
        sample = await adapter.ready_feedback()
        assert sample.sequence == 6
        assert not ws.sent

    asyncio.run(check())


def test_persistent_velocity_blocks_waypoint_load(monkeypatch):
    monkeypatch.setattr(joint_controller, "START_READY_TIMEOUT_S", 0.08)

    async def check():
        adapter, ws = session("left")
        ws.speed = 0.12
        ws.frame_interval = 0.005
        with pytest.raises(MotionNotSubmitted, match="3 consecutive stationary samples.*J5 at 0.120 deg/s"):
            await adapter.move((10,) * 7, 10)
        assert ws.sent == []
        assert adapter.phase is None

    asyncio.run(check())


def test_standstill_wait_renews_the_held_lease(monkeypatch):
    monkeypatch.setattr(joint_controller, "LEASE_HEARTBEAT_S", 0.01)

    async def check():
        adapter, ws = session("left")
        ws.frame_interval = 0.02
        sample = await adapter.ready_feedback()
        assert sample.sequence == 3
        assert len(ws.sent) >= 4
        assert ws.sent == [("session/heartbeat", {}), ("session/status", {})] * (len(ws.sent) // 2)

    asyncio.run(check())


def test_interruption_during_post_load_readiness_prevents_start():
    async def check():
        adapter, ws = session("left")
        cancel = asyncio.Event()
        ready_feedback = adapter.ready_feedback

        async def interrupted_feedback():
            if adapter.phase == "queue_only":
                cancel.set()
            return await ready_feedback()

        adapter.ready_feedback = interrupted_feedback
        with pytest.raises(RuntimeError, match="motion interrupted"):
            await adapter.move((10,) * 7, 10, cancel)
        await adapter.stop()
        assert [name for name, _ in ws.sent] == [
            "robot/set_motion_profile", "robot/load_joint_waypoints", "plan/cancel",
        ]

    asyncio.run(check())


@pytest.mark.parametrize("side,part", [("left", 1), ("right", 2)])
def test_waypoint_rpcs_remain_scoped_and_resume_reuses_queue(side, part):
    async def check():
        adapter, ws = session(side)
        assert await adapter.soft_limits() == ((-90, 90),) * 7
        other_side = "left" if side == "right" else "right"
        assert await adapter.soft_limits(other_side) == ((-90, 90),) * 7
        target = (10,) * 7
        task = await adapter.move(target, 8)
        running = await adapter.feedback()
        assert (running.state, running.motion_id) == ("running", task)
        await adapter.pause()
        paused = await adapter.feedback()
        assert (paused.state, paused.motion_id) == ("paused", task)
        assert await adapter.resume() == task
        await adapter.stop()
        stopped = await adapter.feedback()
        assert stopped.sequence > paused.sequence
        assert (stopped.state, stopped.motion_id) == ("idle", None)
        with pytest.raises(RuntimeError, match="no paused"):
            await adapter.resume()
        assert ws.sent == [
            ("robot/get_soft_limits", {"part": part}),
            ("robot/get_soft_limits", {"part": 3 - part}),
            ("robot/set_motion_profile", {"part": part, "profile": 1}),
            ("robot/load_joint_waypoints", {"part": part, "speed_scale": 0.08,
                                             "waypoints": [{"joints": list(target), "blend_deg": 0}]}),
            ("robot/start_joint_waypoint_path", {"part": part, "loop": 0}),
            ("robot/halt", {"part": part, "brake_level": 0}),
            ("robot/resume_joint_waypoint_path", {"part": part}),
            ("robot/halt", {"part": part, "brake_level": 0}),
            ("plan/cancel", {"part": part}),
        ]

    asyncio.run(check())


def test_cancel_rejection_keeps_task_unconfirmed_and_disables_resume():
    async def check():
        adapter, ws = session("right")
        task = await adapter.move((10,) * 7, 10)
        await adapter.pause()
        ws.cancel_rejected = True
        with pytest.raises(RuntimeError, match="rejected plan/cancel"):
            await adapter.stop()
        assert adapter.task == task
        with pytest.raises(RuntimeError, match="no paused"):
            await adapter.resume()

    asyncio.run(check())


def test_lease_loss_never_sends_motion_or_reacquires():
    async def check():
        adapter, ws = session("left")
        ws.lease_lost = True
        with pytest.raises(RuntimeError, match="lease was lost"):
            await adapter.move((20,) * 7, 10)
        # Nothing was submitted, so there is nothing to halt or cancel.
        await adapter.stop()
        assert ws.sent == []

    asyncio.run(check())


def test_stop_halts_and_cancels_after_the_lease_is_lost_mid_motion():
    async def check():
        adapter, ws = session("left")
        task = await adapter.move((10,) * 7, 10)
        assert task
        # Another HMI client takes control while the arm is moving.
        adapter.owned = False
        adapter.lease_error = "iNex control lease was lost"
        ws.sent.clear()
        await adapter.stop()
        assert [name for name, _ in ws.sent] == ["robot/halt", "plan/cancel"]
        assert adapter.task is None and adapter.phase is None

    asyncio.run(check())


def test_lease_loss_notification_during_stop_does_not_abort_the_stop():
    async def check():
        adapter, ws = session("left")
        await adapter.move((10,) * 7, 10)
        ws.sent.clear()
        ws.lease_lost = True
        await adapter.stop()
        assert [name for name, _ in ws.sent] == ["robot/halt", "plan/cancel"]
        assert adapter.owned is False and adapter.task is None
        with pytest.raises(RuntimeError, match="lease was lost"):
            await adapter.feedback()

    asyncio.run(check())


def test_close_reports_an_unacknowledged_release_after_closing_every_resource(monkeypatch):
    monkeypatch.setattr(joint_controller, "LEASE_RELEASE_TIMEOUT_S", 0.2)

    async def check():
        adapter, ws = session("left")
        send = ws.send_json

        async def ignore_release(request):
            await send(request)
            if request["method"] == "session/release":
                ws.reply = None  # the vendor server never answers

        ws.send_json = ignore_release
        ws.close = AsyncMock()
        adapter.client = Mock(close=AsyncMock())
        with pytest.raises(joint_controller.LeaseReleaseUnconfirmed, match="within 0.2 s"):
            await adapter.close()
        ws.close.assert_awaited_once()
        adapter.client.close.assert_awaited_once()
        assert adapter.owned is False

    asyncio.run(check())


def test_close_waits_beyond_the_normal_rpc_deadline_for_session_release(monkeypatch):
    monkeypatch.setattr(joint_controller, "RPC_REPLY_TIMEOUT_S", 0.1)

    async def check():
        adapter, ws = session("left")
        send = ws.send_json
        delayed = {}

        async def slow_release(request):
            await send(request)
            if request["method"] == "session/release":
                delayed["reply"], ws.reply = ws.reply, None
                asyncio.get_running_loop().call_later(0.3, lambda: setattr(ws, "reply", delayed["reply"]))
            elif request["method"] == "session/status":
                ws.reply["result"] = {"mine": False}

        ws.send_json = slow_release
        ws.frame_interval = 0.01  # let the delayed reply be scheduled
        ws.close = AsyncMock()
        adapter.client = Mock(close=AsyncMock())
        await adapter.close()
        assert [name for name, _ in ws.sent] == ["session/release", "session/status"]

    asyncio.run(check())


def test_post_load_readiness_failure_cancels_only_the_unstarted_queue():
    async def check():
        adapter, ws = session("right")
        ws.busy_after_load = True
        with pytest.raises(RuntimeError, match=r"planner is not idle \(global_active=1, right_arm.planner_state=0\)"):
            await adapter.move((10,) * 7, 10)
        assert adapter.task is None
        await adapter.stop()
        assert [name for name, _ in ws.sent] == ["robot/set_motion_profile", "robot/load_joint_waypoints", "plan/cancel"]
        assert ws.sent[-1] == ("plan/cancel", {"part": 2})
        assert (await adapter.feedback()).state == "idle"

    asyncio.run(check())


def test_unknown_halt_acknowledgement_does_not_cancel_or_claim_stop():
    async def check():
        adapter, ws = session("left")
        task = await adapter.move((10,) * 7, 10)
        ws.halt_reply = {"unexpected": True}
        with pytest.raises(RuntimeError, match=r"halt did not acknowledge success \(result fields: unexpected\)"):
            await adapter.stop()
        assert adapter.task == task
        assert ws.sent[-1][0] == "robot/halt"

    asyncio.run(check())


def test_native_stop_does_not_release_a_nonempty_queue_or_replay_over_websocket():
    async def check():
        adapter, ws = session("left")
        adapter.native = object()
        adapter.task = "held-task"
        adapter.phase = "running"
        commands = []

        async def native(action, args, **options):
            commands.append((action, options.get("lease", True)))
            return {"queue_is_cleared": False}

        adapter._native_command = native
        with pytest.raises(RuntimeError, match="queue was not confirmed empty"):
            await adapter.stop()
        # Stop never needs the lease: halt, cancel and query skip renewal.
        assert commands == [("halt", False), ("cancel", False), ("query", False)]
        assert ws.sent == []
        assert adapter.task == "held-task"

    asyncio.run(check())


def test_native_completion_waits_for_idle_then_refreshes_joint_feedback():
    async def check():
        adapter, ws = session("left")
        adapter.native = object()
        adapter.phase = "running"
        adapter.task = "held-task"
        ws.position = 53
        states = iter((1, 2, 0))
        commands = []

        async def native(action, args):
            commands.append((action, args))
            planner = next(states)
            if planner == 0:
                ws.position = 43
            return {"planner_state": planner, "global_active": int(planner != 0)}

        adapter._native_command = native
        # The HMI has idle frames at the original angles during motion.
        reported_idle = await adapter.feedback()
        assert reported_idle.state == "idle"
        for _ in range(2):
            sample = await adapter.completion_feedback()
            assert (sample.state, sample.motion_id) == ("running", "held-task")
            assert sample.angles_deg[-1] == pytest.approx(53)
        completed = await adapter.completion_feedback()
        assert (completed.state, completed.motion_id) == ("idle", "held-task")
        assert completed.angles_deg[-1] == pytest.approx(43)
        assert commands == [("query", ())] * 3
        assert ws.sent == [("session/status", {})]

    asyncio.run(check())


def test_native_move_confirms_ownership_after_heartbeat_acknowledgement():
    async def check():
        adapter, ws = session("left")
        adapter.native = object()
        adapter.native_writer = Mock(drain=AsyncMock())
        adapter._native_reply = AsyncMock(side_effect=[{"result": {}}, {"result": {"motion_active": 1}}])
        target = [10] * 7

        assert await adapter.move(target, 10)
        assert [method for method, _ in ws.sent] == [
            "robot/set_motion_profile", "session/heartbeat", "session/status", "session/heartbeat", "session/status",
            "session/status",
        ]
        assert [json.loads(call.args[0]) for call in adapter.native_writer.write.call_args_list] == [
            ["load", [target, 0.1]], ["start", []],
        ]

    asyncio.run(check())


@pytest.mark.parametrize("lease_status", [{"mine": False}, {}])
def test_native_load_without_confirmed_ownership_never_marks_a_queue_submitted(lease_status):
    async def check():
        adapter, ws = session("left")
        ws.lease_status = lease_status
        adapter.native = object()
        adapter.native_writer = Mock(drain=AsyncMock())

        with pytest.raises(MotionNotSubmitted, match="cannot verify iNex control lease"):
            await adapter.move((10,) * 7, 10)

        adapter.native_writer.write.assert_not_called()
        assert adapter.phase is None
        assert not adapter.owned

    asyncio.run(check())


def test_controller_releases_nonpreemptive_session_before_switching_arms(monkeypatch):
    monkeypatch.delenv("HELIOS_INEX_NATIVE_MOTION", raising=False)
    assert InexJointController("ws://127.0.0.1:8888/ws").native
    monkeypatch.setenv("HELIOS_INEX_NATIVE_MOTION", "0")

    async def check():
        requests = []
        heartbeat = asyncio.Event()
        owner = None

        async def handler(request):
            nonlocal owner
            socket = web.WebSocketResponse()
            await socket.prepare(request)

            async def send_state():
                while True:
                    for topic, payload in (
                        (SYSTEM, {"state": 1, "powered_mask": 3}),
                        (PLAN, {"global_active": 0, "left_arm": {"planner_state": 0, "plan_mode": 3},
                                "right_arm": {"planner_state": 0, "plan_mode": 3}}),
                        (ESTOP, {"estop_active": 0}),
                        (JOINT, {"pos": {"left_arm": [0] * 7, "right_arm": [0] * 7},
                                 "vel": {"left_arm": [0] * 7, "right_arm": [0] * 7}}),
                    ):
                        await socket.send_json({"method": topic, "params": payload})
                    await asyncio.sleep(0.05)

            publisher = asyncio.create_task(send_state())
            try:
                async for message in socket:
                    data = message.json()
                    method = data["method"]
                    requests.append((method, data["params"]))
                    if "id" not in data:
                        continue
                    if method == "session/acquire":
                        if owner is not None:
                            await socket.send_json({"id": data["id"], "error": {
                                "code": -32000, "message": "iNex control is already owned"}})
                            continue
                        owner = socket
                    if method == "session/release":
                        assert owner is socket
                        owner = None
                        await socket.send_json({"method": "session/control", "params": {"mine": False}})
                    reply = {"mine": owner is socket}
                    await socket.send_json({"id": data["id"], "result": reply})
                    if method == "session/status" and owner is socket:
                        heartbeat.set()
            finally:
                # A disconnect alone leaves the global lease held until expiry.
                publisher.cancel()
                await asyncio.gather(publisher, return_exceptions=True)
            return socket

        app = web.Application()
        app.router.add_get("/ws", handler)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, "127.0.0.1", 0)
        await site.start()
        port = runner.addresses[0][1]
        control = InexJointController(f"ws://127.0.0.1:{port}/ws")
        assert not control.native
        try:
            for side in ("right", "left"):
                heartbeat.clear()
                await asyncio.to_thread(control.acquire, side)
                try:
                    sample = await asyncio.to_thread(control.feedback, side)
                    assert sample.state == "idle"
                    await asyncio.wait_for(heartbeat.wait(), 2)
                finally:
                    await asyncio.to_thread(control.release, side)
        finally:
            await runner.cleanup()
        acquire = ("session/acquire", {"name": "Motus Helios Joint Move", "force": False})
        release = ("session/release", {})
        assert [request for request in requests if request[0] in ("session/acquire", "session/release")] == [
            acquire, release, acquire, release,
        ]
        for idx, request in enumerate(requests):
            if request == release:
                assert requests[idx + 1] == ("session/status", {})
        assert owner is None
        assert control._session is None

    asyncio.run(check())


def test_missing_motion_artifacts_names_each_absent_host_file(tmp_path, monkeypatch):
    """The deployment reports the missing artefact instead of refusing to start.

    The SDK and the machine ID are the robot's, not the image's, so a Helios
    host or a test rig without them has to keep serving joints, cameras, depth
    and odometry; `arm_control` is the only card that goes unavailable.
    """
    from pathlib import Path

    from rokae.helios import joint_controller as jc

    monkeypatch.setattr(jc, "INEX_SDK_DIR", tmp_path / "sdk")
    monkeypatch.setattr(jc, "INEX_MACHINE_ID_FILE", tmp_path / "config" / "machine_id")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    missing = jc.missing_motion_artifacts()
    assert len(missing) == 3
    assert "iNex SDK" in missing[0] and "machine ID" in missing[1]
    assert "AGENT_CORE_CA_CERT unset" in missing[2]

    # A directory where the file belongs is what Docker leaves behind when the
    # bind source is absent, and it counts as missing, not as present.
    (tmp_path / "sdk" / "env.sh").mkdir(parents=True)
    (tmp_path / "config" / "machine_id").mkdir(parents=True)
    certificate = tmp_path / "cert.pem"
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(certificate))
    assert len(jc.missing_motion_artifacts()) == 3

    (tmp_path / "sdk" / "env.sh").rmdir()
    (tmp_path / "sdk" / "env.sh").write_text("", encoding="utf-8")
    (tmp_path / "config" / "machine_id").rmdir()
    (tmp_path / "config" / "machine_id").write_text("inex-test", encoding="utf-8")
    certificate.write_text("", encoding="utf-8")
    assert jc.missing_motion_artifacts() == []

    # The websocket backend needs none of them.
    monkeypatch.setenv("HELIOS_INEX_NATIVE_MOTION", "0")
    control = jc.InexJointController("ws://127.0.0.1:8888/ws")
    assert control.motion_artifacts() == []
    monkeypatch.setattr(jc, "INEX_SDK_DIR", Path(tmp_path / "absent"))
    monkeypatch.setenv("HELIOS_INEX_NATIVE_MOTION", "1")
    assert jc.InexJointController("ws://127.0.0.1:8888/ws").motion_artifacts()
