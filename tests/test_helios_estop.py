import asyncio
import json
import sys
import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from aiohttp import web

from common.vendor_runtime import DriverBundle
from rokae.helios import estop
from rokae.helios.device import HeliosJoints
from rokae.helios.estop import HeliosEstop, parse_estop, parse_power
from rokae.helios.joint_controller import InexJointController


def test_estop_source_and_power_flags():
    for mask, physical, remote in [(0, False, False), (1, False, True),
                                   (2, True, False), (4, True, False),
                                   (7, True, True), (8, False, False),
                                   ("1", None, None)]:
        result = parse_estop({"method": "safety/estop_status", "params": {
            "estop_active": bool(mask), "source_mask": mask,
        }})
        assert (result["is_estop"], result["is_remote_estop"]) == (physical, remote)
    for mask, powered in [(0, False), (1, True), (2, True), (4, True), (8, True), (16, False)]:
        assert parse_power({"method": "robot/system_status",
                            "params": {"powered_mask": mask}}) is powered


def test_recorded_inex_replies(monkeypatch):
    # Read-only captures in VALIDATION.md. The probe used integer request ID 17.
    assert parse_estop({"jsonrpc": "2.0", "method": "safety/estop_status", "params": {
        "estop_active": 0, "phase": 0, "source_mask": 0,
    }}) == {"estop_active": False, "is_estop": False, "is_remote_estop": False}
    assert parse_power({"method": "robot/system_status", "params": {
        "powered_mask": 8, "activity": 0,
    }}) is True
    monkeypatch.setattr(estop, "UPTIME_REQUEST_ID", 17)
    assert estop.parse_uptime({"id": 17, "jsonrpc": "2.0", "result": {"system_uptime_s": 21168}}) == 21168


def test_uptime_rejects_unobserved_fields_and_id_types():
    for result in ({"uptime_s": 30}, {"system_uptime_s": True}, {"system_uptime_s": -1}):
        with pytest.raises(ValueError, match="uptime"):
            estop.parse_uptime({"id": 1, "result": result})
    for invalid_id in ("1", True, 1.0):
        with pytest.raises(ValueError, match="id"):
            estop.parse_uptime({"id": invalid_id, "result": {"system_uptime_s": 30}})
    assert estop.parse_uptime({"id": 2, "result": {"system_uptime_s": 30}}) is None
    assert estop.parse_uptime({"method": "session/hello"}) is None


def test_estop_publishes_changed_state_before_periodic_refresh(monkeypatch):
    now = 10.0
    monkeypatch.setattr(estop, "time", SimpleNamespace(monotonic=lambda: now))
    samples = []
    data = {"estop_active": False, "is_estop": False, "is_remote_estop": False}
    snapshot = {"estop": data, "available": True, "state": "online",
                "connected": True, "received_at_ms": 1000}
    power = {"power": False, "available": True}
    uptime = {"available": True, "uptime": 60, "age_ms": 1300}
    clients = [Mock(snapshot=Mock(return_value=value)) for value in (snapshot, power, uptime)]
    card = HeliosEstop({}, clients=clients)
    card.start()
    card._publisher = SimpleNamespace(publish=lambda msg: samples.append(json.loads(msg.data)))
    card._message_type = SimpleNamespace

    card._publish()
    assert samples[-1] == {
        "is_estop": False, "is_remote_estop": False, "is_power_on": False,
        "work_time": 61, "state": "online", "source": "deployment",
    }
    snapshot["received_at_ms"] = 1100
    uptime["age_ms"] = 2000
    now = 10.1
    card._publish()
    assert len(samples) == 1

    data["estop_active"] = True
    now = 10.2
    card._publish()
    assert len(samples) == 2
    assert samples[-1]["state"] == "estop_active"
    assert samples[-1]["is_estop"] is False
    assert samples[-1]["is_remote_estop"] is False

    snapshot.update(available=False, state="reconnecting", connected=False)
    power["available"] = False
    uptime["available"] = False
    now = 10.3
    card._publish()
    assert len(samples) == 3
    assert samples[-1]["is_estop"] is None
    assert samples[-1]["is_power_on"] is None
    assert samples[-1]["work_time"] is None

    now = 11.4
    card._publish()
    assert len(samples) == 4
    assert samples[-1]["state"] == "reconnecting"


@pytest.fixture
def estop_ros(monkeypatch):
    first_node, second_node = Mock(), Mock()
    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(
        Node=Mock(side_effect=[first_node, second_node]),
    ))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=SimpleNamespace))
    ros2 = SimpleNamespace(ctx_core=object(), executor_core=Mock())
    return ros2, first_node, second_node


def test_estop_canvas_stop_releases_ros_resources_and_can_restart(estop_ros):
    ros2, first_node, second_node = estop_ros
    client = Mock()
    client.snapshot.return_value = {"available": False, "state": "idle"}
    power_client, uptime_client = Mock(), Mock()
    power_client.snapshot.return_value = uptime_client.snapshot.return_value = {"available": False}
    card = HeliosEstop({}, ros2=ros2, clients=(client, power_client, uptime_client))
    bundle = DriverBundle([card])

    assert bundle.dispatch("estop", {"action": "start"})["state"] == "running"
    assert bundle.dispatch("estop", {"action": "start"})["state"] == "running"
    for source in (client, power_client, uptime_client):
        source.start.assert_called_once_with()
    ros2.executor_core.add_node.assert_called_once_with(first_node)
    timer_callback = first_node.create_timer.call_args.args[1]
    assert bundle.dispatch("estop", {"action": "stop"})["state"] == "idle"
    ros2.executor_core.remove_node.assert_called_once_with(first_node)
    first_node.destroy_node.assert_called_once_with()
    for source in (client, power_client, uptime_client):
        source.stop.assert_called_once_with()

    timer_callback()
    first_node.create_publisher.return_value.publish.assert_called_once()

    assert bundle.dispatch("estop", {"action": "start"})["state"] == "running"
    ros2.executor_core.add_node.assert_called_with(second_node)
    second_node.create_timer.assert_called_once()
    bundle.dispatch("estop", {"action": "stop"})
    second_node.destroy_node.assert_called_once_with()


@pytest.mark.parametrize("failed_index", [0, 1, 2])
def test_estop_stop_failure_releases_node_and_retries_before_restart(estop_ros, failed_index):
    ros2, first, second = estop_ros
    sources = [Mock() for _ in range(3)]
    sources[0].snapshot.return_value = {"available": True, "state": "online",
                                        "estop": {"is_estop": False, "is_remote_estop": False}}
    sources[1].snapshot.return_value = {"available": True, "power": True}
    sources[2].snapshot.return_value = {"available": True, "uptime": 10, "age_ms": 0}
    card = HeliosEstop({}, ros2=ros2, clients=sources)
    card.start()
    assert card.payload()["state"] == "online"
    sources[failed_index].stop.side_effect = RuntimeError("worker did not stop")
    with pytest.raises(RuntimeError, match="worker did not stop"):
        card.stop()
    for source in sources:
        source.stop.assert_called_once()
    ros2.executor_core.remove_node.assert_called_once_with(first)
    first.destroy_node.assert_called_once()
    idle = {"state": "idle", "source": "deployment", "is_estop": None, "is_remote_estop": None,
            "is_power_on": None, "work_time": None}
    assert card.payload() == idle
    assert json.loads(first.create_publisher.return_value.publish.call_args.args[0].data) == idle
    with pytest.raises(RuntimeError, match="worker did not stop"):
        card.dispatch("start", {})
    for source in sources:
        source.start.assert_called_once()
    assert card.payload() == idle
    sources[failed_index].stop.side_effect = None
    card.start()
    assert card.payload()["state"] == "online"
    for source in sources:
        assert source.start.call_count == 2
    card.stop()
    second.destroy_node.assert_called_once()


@pytest.mark.parametrize("partial_start", [False, True])
def test_estop_cleanup_does_not_hold_publish_lock(partial_start):
    sources = [Mock() for _ in range(3)]
    card = HeliosEstop({}, clients=sources)
    entered, release = threading.Event(), threading.Event()

    def slow_stop():
        entered.set()
        release.wait(5)

    sources[0].stop.side_effect = slow_stop
    if partial_start:
        sources[1].start.side_effect = RuntimeError("start failed")
    else:
        card.start()

    with ThreadPoolExecutor(max_workers=2) as pool:
        cleanup = pool.submit(card.start if partial_start else card.stop)
        try:
            assert entered.wait(2)
            pool.submit(card._publish).result(timeout=1)
            assert pool.submit(card.payload).result(timeout=1)["state"] == "idle"
            # Switching the shared address must not join the same workers again.
            if not partial_start:
                joints = HeliosJoints({"state_url": "ws://localhost/old"},
                                      on_state_url_change=card.configure_state_url)
                args = {"_tool_name": "joints", "state_url": "ws://localhost/next"}
                pool.submit(joints.dispatch, "config", args).result(timeout=1)
                assert joints.client.url == card._state_url == args["state_url"]
        finally:
            release.set()
        if partial_start:
            with pytest.raises(RuntimeError, match="start failed"):
                cleanup.result(timeout=2)
        else:
            cleanup.result(timeout=2)
    for source in sources:
        source.stop.assert_called_once()


@pytest.mark.parametrize("slow_index", [0, 2])
def test_shared_timers_can_publish_while_old_endpoint_stops(slow_index):
    stopping, release = threading.Event(), threading.Event()
    config = {"state_url": "ws://localhost/old"}
    old = [Mock(url=config["state_url"]) for _ in range(5)]

    def slow_stop():
        stopping.set()
        release.wait(5)

    old[slow_index].stop.side_effect = slow_stop
    card = HeliosEstop(config, clients=old[2:])
    card._publisher = Mock()
    card._message_type = SimpleNamespace
    joints = HeliosJoints(config, client=old[0], scope_client=old[1], on_state_url_change=card.configure_state_url)
    bundle = DriverBundle([joints, card])
    args = {"action": "config", "state_url": "ws://localhost/next"}
    switch = threading.Thread(target=bundle.dispatch, args=("joints", args))
    switch.start()
    try:
        assert stopping.wait(2)
        # The ROS executor runs both callbacks on one thread, in either order.
        def tick():
            joints._publish()
            card._publish()

        timer = threading.Thread(target=tick)
        timer.start()
        timer.join(1)
        assert not timer.is_alive()
        payload = json.loads(card._publisher.publish.call_args.args[0].data)
        assert payload["is_estop"] is None
    finally:
        release.set()
        switch.join(2)
    assert not switch.is_alive()
    for client in old:
        client.stop.assert_called_once()


@pytest.mark.parametrize("failed_index", [0, 2])
def test_cleanup_failure_keeps_shared_endpoint_and_attempts_every_stop(failed_index):
    config = {"state_url": "ws://localhost/old"}
    new = "ws://localhost/new"
    old = [Mock(url=config["state_url"]) for _ in range(5)]
    old[failed_index].stop.side_effect = RuntimeError("feedback worker did not stop")
    card = HeliosEstop(config, clients=tuple(old[2:]))
    joints = HeliosJoints(config, client=old[0], scope_client=old[1], on_state_url_change=card.configure_state_url)
    with pytest.raises(RuntimeError, match="worker did not stop"):
        joints.dispatch("config", {"_tool_name": "joints", "state_url": new})
    assert joints.client.url == joints.scope_client.url == card._state_url == new
    assert all(client.url == new for client in card._clients)
    for client in old:
        client.stop.assert_called_once()


def test_failed_start_rolls_back_both_sources(monkeypatch):
    config = {"state_url": "ws://localhost/old"}
    old = [Mock(url=config["state_url"]) for _ in range(5)]
    card = HeliosEstop(config, clients=tuple(old[2:]))
    joints = HeliosJoints(config, client=old[0], scope_client=old[1], on_state_url_change=card.configure_state_url)
    joints.start()
    card.start()
    replacements = [Mock() for _ in range(5)]
    monkeypatch.setattr(joints, "_new_client", Mock(side_effect=replacements[:2]))
    monkeypatch.setattr(card, "_new_clients", lambda url: tuple(replacements[2:]))
    replacements[3].start.side_effect = RuntimeError("cannot start subscriber")
    with pytest.raises(RuntimeError, match="cannot start subscriber"):
        joints.dispatch("config", {"_tool_name": "joints", "state_url": "ws://localhost/new"})
    assert [joints.client, joints.scope_client, *card._clients] == old
    assert card._state_url == config["state_url"]
    for client in old:
        client.stop.assert_not_called()
    for client in replacements[:4]:
        client.stop.assert_called_once()
    replacements[4].start.assert_not_called()


def test_estop_marks_override_even_when_readings_match(monkeypatch):
    monkeypatch.delenv("HELIOS_STATE_URL", raising=False)
    monkeypatch.setattr(estop, "time", SimpleNamespace(monotonic=lambda: 10.0))
    config = {"state_url": "ws://localhost/deployed"}
    motion = InexJointController(config["state_url"])

    # No socket or motion session. Both endpoints report identical, fresh data.
    def clients(url):
        status = {"available": True, "state": "online",
                  "estop": {"is_estop": False, "is_remote_estop": False}}
        return (Mock(url=url, snapshot=Mock(return_value=status)),
                Mock(url=url, snapshot=Mock(return_value={"available": False})),
                Mock(url=url, snapshot=Mock(return_value={"available": False})))

    card = HeliosEstop(config, clients=clients(motion.url))
    monkeypatch.setattr(card, "_new_clients", clients)
    joints = HeliosJoints(config, on_state_url_change=card.configure_state_url)
    bundle = DriverBundle([joints, card])
    samples = []
    card._publisher = SimpleNamespace(publish=lambda msg: samples.append(json.loads(msg.data)))
    card._message_type = SimpleNamespace
    card.start()
    try:
        switches = [(None, "deployment"), ("ws://localhost/other", "override"), ("default", "deployment")]
        for index, (url, source) in enumerate(switches, 1):
            if url:
                bundle.dispatch("joints", {"action": "config", "state_url": url})
            assert motion.url == config["state_url"]
            assert (joints.client.url == motion.url) == (source == "deployment")
            card._publish()
            assert len(samples) == index
            assert samples[-1] == bundle.dispatch("estop", {"action": "read"})["data"]
            assert samples[-1]["source"] == source
            assert samples[-1]["is_estop"] is False
            assert "ws://" not in json.dumps(samples[-1])
    finally:
        card.stop()


@pytest.mark.parametrize("use_env_override", [False, True])
def test_estop_shared_state_url_switches_all_sources(monkeypatch, use_env_override):
    async def scenario():
        connections = {"primary": set(), "alternate": set()}

        async def handler(request):
            endpoint = request.match_info["endpoint"]
            alternate = endpoint == "alternate"
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            try:
                message = await ws.receive_json()
                if message["method"] == "system/uptime":
                    reply = {"id": message["id"], "result": {
                        "system_uptime_s": 220 if alternate else 120,
                    }}
                else:
                    topic, = message["params"]
                    if topic in ("joint/state", "joint/scope"):
                        async for _ in ws:
                            pass
                        return ws
                    params = {
                        "safety/estop_status": {"estop_active": alternate, "source_mask": 2 if alternate else 0},
                        "robot/system_status": {"powered_mask": 1 if alternate else 0},
                    }
                    reply = {"method": topic, "params": params[topic]}
                connections[endpoint].add(ws)
                await ws.send_json(reply)
                async for _ in ws:
                    pass
            finally:
                connections[endpoint].discard(ws)
            return ws

        app = web.Application()
        app.router.add_get("/{endpoint}", handler)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, "127.0.0.1", 0)
        await site.start()
        base = f"ws://127.0.0.1:{runner.addresses[0][1]}"
        primary, alternate = f"{base}/primary", f"{base}/alternate"
        if use_env_override:
            monkeypatch.setenv("HELIOS_STATE_URL", primary)
        else:
            monkeypatch.delenv("HELIOS_STATE_URL", raising=False)
        config = {"state_url": f"{base}/unused" if use_env_override else primary}
        card = HeliosEstop(config)
        joints = HeliosJoints(config, on_state_url_change=card.configure_state_url)
        bundle = DriverBundle([joints, card])

        async def dispatch(action, *, tool_name="estop", **args):
            return await asyncio.to_thread(bundle.dispatch, tool_name, {"action": action, **args})

        async def expect_source(endpoint, other, enabled, uptime):
            async def check():
                while True:
                    data = card.payload()
                    if (not connections[other] and len(connections[endpoint]) == 3
                            and data["is_estop"] is enabled and data["is_remote_estop"] is False
                            and data["is_power_on"] is enabled
                            and data["work_time"] is not None and uptime <= data["work_time"] < uptime + 10):
                        return
                    await asyncio.sleep(0.01)

            await asyncio.wait_for(check(), 3)
            expected = "deployment" if endpoint == "primary" else "override"
            assert (await dispatch("read"))["data"]["source"] == expected

        try:
            tools = {tool["name"]: tool for tool in bundle.get_all_tools()}
            assert "configSchema" not in tools["estop"]
            field = tools["joints"]["configSchema"]["properties"]["state_url"]
            assert field["scope"] == "shared" and field["x-sensitive"] is True
            await dispatch("start")
            await expect_source("primary", "alternate", False, 120)

            for action in ("start", "config"):
                for empty in (None, ""):
                    await dispatch(action, state_url=empty)
                with pytest.raises(ValueError, match="shared state_url on the joints card"):
                    await dispatch(action, state_url=alternate)
            await expect_source("primary", "alternate", False, 120)

            for invalid in ("https://localhost/invalid", 1):
                with pytest.raises(ValueError, match="state_url"):
                    await dispatch("config", tool_name="joints", state_url=invalid)
            assert joints.client.url == joints.scope_client.url == primary
            await expect_source("primary", "alternate", False, 120)

            assert (await dispatch("config", tool_name="joints", state_url=alternate))["state"] == "configured"
            assert joints.client.url == joints.scope_client.url == alternate
            await expect_source("alternate", "primary", True, 220)
            active = connections["alternate"].copy()
            for saved in (None, "", alternate):
                await dispatch("config", tool_name="joints", state_url=saved)
                assert joints.client.url == joints.scope_client.url == alternate
            await dispatch("config")
            assert connections["alternate"] == active

            await dispatch("stop")
            assert card.payload()["source"] == "override"
            await dispatch("config", tool_name="joints", state_url="default")
            assert joints.client.url == joints.scope_client.url == primary
            assert joints.client.snapshot()["state"] == "idle"
            assert joints.scope_client.snapshot()["state"] == "idle"
            assert card.payload()["state"] == "idle"
            assert card.payload()["source"] == "deployment"
            await dispatch("start")
            await expect_source("primary", "alternate", False, 120)

            await dispatch("stop")
            await dispatch("start", tool_name="joints", state_url=alternate)
            assert joints.client.snapshot()["state"] != "idle"
            assert card.payload()["state"] == "idle"
            await dispatch("start")
            await expect_source("alternate", "primary", True, 220)
        finally:
            await asyncio.to_thread(bundle.stop_all)
            await runner.cleanup()

    asyncio.run(scenario())


def test_estop_stream_clears_state_until_new_valid_sample_after_reconnect(monkeypatch):
    monkeypatch.setattr(estop, "UPTIME_POLL_S", 0.3)

    async def scenario():
        sockets = {topic: asyncio.Queue() for topic in (
            "safety/estop_status", "robot/system_status", "system/uptime",
        )}

        async def handler(request):
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            request = await ws.receive_json()
            if request["method"] == "system/uptime":
                await sockets["system/uptime"].put((ws, request))
                async for frame in ws:
                    await sockets["system/uptime"].put((ws, json.loads(frame.data)))
            else:
                await sockets[request["params"][0]].put((ws, request))
                async for _ in ws:
                    pass
            return ws

        app = web.Application()
        app.router.add_get("/ws", handler)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, "127.0.0.1", 0)
        await site.start()
        url = f"ws://127.0.0.1:{runner.addresses[0][1]}/ws"
        card = HeliosEstop({"state_url": url, "reconnect_delay_s": 0.05,
                            "estop_stale_timeout_s": 0.7})
        bundle = DriverBundle([card])

        def read():
            return bundle.dispatch("estop", {})["data"]

        async def wait_for(predicate):
            async def poll():
                while not predicate():
                    await asyncio.sleep(0.01)
            await asyncio.wait_for(poll(), 3)

        async def send(ws, active):
            await ws.send_json({"method": "safety/estop_status", "params": {
                "estop_active": active, "source_mask": 1 if active == 1 else 0,
            }})

        try:
            assert bundle.get_all_tools()[0]["topic_out"] == [
                {"topic": "/rokae_helios/state/estop", "format": "data/json"}
            ]
            assert read()["is_estop"] is None
            assert read()["is_power_on"] is None
            assert read()["work_time"] is None
            bundle.dispatch("estop", {"action": "start"})
            estop_sockets = sockets["safety/estop_status"]
            ws, request = await asyncio.wait_for(estop_sockets.get(), 3)
            assert request == {"jsonrpc": "2.0", "method": "subscribe",
                               "params": ["safety/estop_status"]}
            await send(ws, 1)
            await wait_for(lambda: read()["is_remote_estop"] is True)
            assert read()["state"] == "estop_active"
            power_socket, _ = await asyncio.wait_for(sockets["robot/system_status"].get(), 3)
            await power_socket.send_json({"method": "robot/system_status",
                                          "params": {"powered_mask": 0}})
            await wait_for(lambda: read()["is_power_on"] is False)
            uptime_sockets = sockets["system/uptime"]
            uptime_socket, request = await asyncio.wait_for(uptime_sockets.get(), 3)
            assert request == {"jsonrpc": "2.0", "id": 1, "method": "system/uptime", "params": {}}
            await uptime_socket.send_json({"jsonrpc": "2.0", "id": 1,
                                           "result": {"system_uptime_s": 120}})
            await wait_for(lambda: read()["work_time"] == 120)
            again, _ = await asyncio.wait_for(uptime_sockets.get(), 3)
            assert again is uptime_socket
            await uptime_socket.close()
            await wait_for(lambda: read()["work_time"] is None)
            await ws.close()

            ws, _ = await asyncio.wait_for(estop_sockets.get(), 3)
            assert read()["state"] == "waiting"
            assert read()["is_estop"] is None
            await send(ws, 0)
            await wait_for(lambda: read()["is_remote_estop"] is False)
            await send(ws, "0")
            await wait_for(lambda: read()["state"] == "invalid")
            assert read()["is_remote_estop"] is None
            await send(ws, 0)
            await wait_for(lambda: read()["is_remote_estop"] is False)
            # A healthy power stream must not prevent a silent estop subscription
            # from reconnecting, or be dropped when that connection is renewed.
            async def wait_for_estop_reconnect():
                while estop_sockets.empty():
                    await power_socket.send_json({"method": "robot/system_status",
                                                  "params": {"powered_mask": 1}})
                    await asyncio.sleep(0.1)

            await asyncio.wait_for(wait_for_estop_reconnect(), 3)
            assert read()["is_remote_estop"] is None
            assert read()["is_power_on"] is True
        finally:
            await asyncio.to_thread(card.stop)
            await runner.cleanup()

    asyncio.run(scenario())
