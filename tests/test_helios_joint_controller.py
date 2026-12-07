import asyncio
import math

import pytest
from aiohttp import web

from rokae.helios.joint_controller import ESTOP, JOINT, PLAN, SYSTEM, InexJointController, InexSession


class Socket:
    def __init__(self, group):
        self.group = group
        self.sent = []
        self.reply = None
        self.frames = []
        self.planner = 0
        self.position = 0
        self.cancel_rejected = False
        self.lease_lost = False

    async def send_json(self, request):
        self.sent.append((request["method"], request["params"]))
        method = request["method"]
        result = {"status": 0}
        if method == "robot/get_soft_limits":
            result.update(n=7, q_min_deg=[-90] * 7, q_max_deg=[90] * 7)
        elif method in ("robot/start_joint_waypoint_path", "robot/resume_joint_waypoint_path"):
            self.planner = 1
            result["motion_active"] = 1
        elif method == "robot/halt":
            self.planner = 0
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
            self.frames = [
                (SYSTEM, {"state": 1 + self.planner, "powered_mask": 3}),
                (PLAN, {"global_active": self.planner, self.group: {"planner_state": self.planner, "plan_mode": 3}}),
                (ESTOP, {"estop_active": 0}),
                (JOINT, {"pos": {self.group: [math.radians(self.position)] * 7}, "vel": {self.group: [0] * 7}}),
            ]
        method, params = self.frames.pop(0)
        return {"method": method, "params": params}


def session(side):
    adapter = InexSession(side)
    adapter.owned = True
    adapter.socket = Socket(adapter.group)
    return adapter, adapter.socket


@pytest.mark.parametrize("side,part", [("left", 1), ("right", 2)])
def test_waypoint_rpcs_remain_scoped_and_resume_reuses_queue(side, part):
    async def check():
        adapter, ws = session(side)
        assert await adapter.soft_limits() == ((-90, 90),) * 7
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
        with pytest.raises(RuntimeError, match="lease is not held"):
            await adapter.stop()
        assert ws.sent == []

    asyncio.run(check())


def test_controller_holds_nonpreemptive_session_and_closes_loopback_transport():
    async def check():
        requests = []
        heartbeat = asyncio.Event()

        async def handler(request):
            socket = web.WebSocketResponse()
            await socket.prepare(request)

            async def send_state():
                while True:
                    for topic, payload in (
                        (SYSTEM, {"state": 1, "powered_mask": 1}),
                        (PLAN, {"global_active": 0, "left_arm": {"planner_state": 0, "plan_mode": 3}}),
                        (ESTOP, {"estop_active": 0}),
                        (JOINT, {"pos": {"left_arm": [0] * 7}, "vel": {"left_arm": [0] * 7}}),
                    ):
                        await socket.send_json({"method": topic, "params": payload})
                    await asyncio.sleep(0.05)

            publisher = asyncio.create_task(send_state())
            try:
                async for message in socket:
                    data = message.json()
                    requests.append((data["method"], data["params"]))
                    if "id" in data:
                        await socket.send_json({"id": data["id"], "result": {"mine": True}})
                    if data["method"] == "session/heartbeat":
                        heartbeat.set()
            finally:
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
        try:
            await asyncio.to_thread(control.acquire, "left")
            try:
                sample = await asyncio.to_thread(control.feedback, "left")
                assert sample.state == "idle"
                await asyncio.wait_for(heartbeat.wait(), 2)
            finally:
                await asyncio.to_thread(control.release, "left")
        finally:
            await runner.cleanup()
        assert requests[0][0] == "subscribe"
        assert requests[1] == ("session/acquire", {"name": "Motus Helios Joint Move", "force": False})
        assert {name for name, _ in requests} == {"subscribe", "session/acquire", "session/heartbeat"}
        assert control._session is None

    asyncio.run(check())
