"""Motor telemetry wire contract, freshness, canvas lifecycle and ROS publication."""

import asyncio
import copy
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest import IsolatedAsyncioTestCase
from unittest.mock import Mock, patch

import yaml
from aiohttp import web
from aiohttp.test_utils import TestServer as WebSocketServer

from common.vendor_runtime import DriverBundle
from rokae.helios.feedback import GROUPS
from rokae.helios.motor_feedback import ETHERCAT, HARDWARE, SERVO, SYSTEM, TOPICS
from rokae.helios.motor_state import HeliosMotorState


def motor_frames():
    banks = {}
    for group, width, active in (("left_arm", 7, 7), ("right_arm", 7, 7), ("body", 6, 4), ("extend", 6, 2)):
        banks[group] = {"online": [i < active for i in range(width)], "enable": [False] * width,
                        "error": [False] * width, "error_code": [0] * width}
    data = {
        SERVO: banks,
        HARDWARE: {"fault_code": 0, "fault_message": "", "hardware_error_code": 0,
                   "is_hardware_error": False, "is_all_op": True},
        ETHERCAT: {"slave_count": 2, "slaves": [{"position": 0, "name": "extend_2", "al_state": 8},
                                                {"position": 1, "name": "body_4", "al_state": 8}]},
        SYSTEM: {"powered_mask": 0, "robot_mode": 5},
    }
    return {topic: {"jsonrpc": "2.0", "method": topic, "params": params} for topic, params in data.items()}


async def until(predicate):
    async def poll():
        while not predicate():
            await asyncio.sleep(0.01)
    await asyncio.wait_for(poll(), timeout=4)


def assert_no_readings(payload):
    for group, names in GROUPS.items():
        assert [m["name"] for m in payload[group]] == list(names)
        assert all(v is None for m in payload[group] for k, v in m.items() if k != "name")
    for key in ("all_online", "all_enabled", "fault_count", "hardware_fault_code", "hardware_fault_message",
                "hardware_error_code", "is_hardware_error", "ethercat_slave_count", "ethercat_all_op",
                "powered_mask", "robot_mode", "age_ms", "received_at_ms"):
        assert payload[key] is None
    assert payload["health"] == "unknown"


class TestMotorState(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.frames = motor_frames()
        self.sockets = []
        self.requests = []
        self.subscriptions = [{"jsonrpc": "2.0", "method": "subscribe", "params": [t]} for t in TOPICS]
        app = web.Application()
        app.router.add_get("/ws", self.handle)
        server = WebSocketServer(app, host="127.0.0.1")
        await server.start_server()
        self.addAsyncCleanup(server.close)
        self.url = str(server.make_url("/ws").with_scheme("ws"))

        self.node = Mock()
        self.publisher = self.node.create_publisher.return_value
        ros = SimpleNamespace(ctx_core=object(), executor_core=Mock())
        modules = {"rclpy.node": SimpleNamespace(Node=Mock(return_value=self.node)),
                   "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock(),
                                                DurabilityPolicy=Mock(), HistoryPolicy=Mock()),
                   "std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}
        with patch.dict(sys.modules, modules), patch.dict(os.environ, HELIOS_STATE_URL=self.url):
            self.card = HeliosMotorState({"state_url": "ws://127.0.0.1/unused", "stale_timeout_s": 0.4,
                                         "reconnect_delay_s": 0.2}, "test_helios", ros)
            self.bundle = DriverBundle([self.card])
            self.card.start()
        self.addAsyncCleanup(asyncio.to_thread, self.card.stop)

    async def handle(self, request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        self.sockets.append(ws)
        async for msg in ws:
            self.requests.append(msg.json())
        return ws

    def call(self, action, **params):
        return self.bundle.dispatch("motor_state", {"action": action, **params})

    def canvas_frame(self):
        self.node.create_timer.call_args.args[1]()
        return json.loads(self.publisher.publish.call_args.args[0].data)

    async def start_card(self):
        connections = len(self.sockets) + 1
        assert self.call("start")["state"] == "running"
        await until(lambda: len(self.requests) >= connections * len(TOPICS))
        assert self.requests == self.subscriptions * connections
        return self.sockets[-1]

    async def feed(self, ws):
        for message in self.frames.values():
            await ws.send_json(message)
        await until(lambda: all(s["state"] == "online" for s in self.card.payload()["sources"].values()))

    async def test_on_demand_canvas_lifecycle_and_ros_publication(self):
        info = self.call("info")
        assert info["type"] == "sensor" and info["readOnly"] and info["state"] == "idle"
        assert info["topic_out"] == [{"topic": "/test_helios/state/motors", "format": "data/json"}]
        assert [c.args[1] for c in self.node.create_publisher.call_args_list] == [
            t["topic"] for t in info["topic_out"]]
        assert info["configSchema"]["properties"]["state_url"]["x-sensitive"]
        descriptor = Path(__file__).resolve().parents[1] / "rokae/helios/driver.yaml"
        assert {"name": "motor_state", "type": "sensor"} in yaml.safe_load(descriptor.read_text())["cards"]
        self.call("config", state_url=self.url + "?card=motor_state")
        assert_no_readings(self.bundle.dispatch("motor_state", {})["data"])
        interval, tick = self.node.create_timer.call_args.args
        assert interval == 0.2
        timer = self.node.create_timer.return_value
        timer.cancel.assert_called_once()
        tick()
        self.publisher.publish.assert_not_called()
        assert self.sockets == []

        ws = await self.start_card()
        self.call("start")
        await self.feed(ws)
        data = self.canvas_frame()
        assert data["online"] == [True] * 20
        assert data["offline_joints"] == data["motor_errors"] == []
        assert data["disabled_joints"] == list(range(20)) and data["fault_count"] == 0
        timer.reset.assert_called_once()
        with self.assertRaises(ValueError):
            self.call("config", state_url="http://invalid.local/ws")
        assert self.card.payload()["state"] == "online"

        assert (await asyncio.to_thread(self.call, "stop"))["state"] == "idle"
        await until(lambda: ws.closed)
        idle = json.loads(self.publisher.publish.call_args.args[0].data)
        assert list(idle) == list(data)
        assert idle["state"] == "idle" and idle["fault_count"] is None
        for key in ("online", "enabled", "error", "error_code"):
            assert idle[key] == [None] * 20
        for key in ("offline_joints", "disabled_joints", "motor_errors"):
            assert idle[key] is None
        assert_no_readings(self.call("read")["data"])
        publications = self.publisher.publish.call_count
        tick()
        assert self.publisher.publish.call_count == publications
        await self.start_card()
        assert self.card.payload()["state"] == "waiting"
        assert_no_readings(self.card.payload())

    async def test_canvas_publishes_diagnostics_without_joint_telemetry(self):
        ws = await self.start_card()
        expected_sources = {"hardware/servo_status", "hardware/hardware_status",
                            "hardware/ethercat_slaves_status", "robot/system_status"}
        assert {r["params"][0] for r in self.requests} == expected_sources
        banks = self.frames[SERVO]["params"]
        banks["left_arm"]["online"][3] = False
        banks["right_arm"]["enable"][4] = True
        banks["body"]["error"][0] = True
        banks["extend"]["error_code"][1] = 35
        await self.feed(ws)
        data = self.call("read")["data"]
        frame = self.canvas_frame()
        assert set(frame) == {"online", "enabled", "error", "error_code", "offline_joints", "disabled_joints",
                              "motor_errors", "all_online", "all_enabled", "fault_count", "hardware_fault_code",
                              "hardware_fault_message", "hardware_error_code", "is_hardware_error",
                              "ethercat_slave_count", "ethercat_all_op", "powered_mask", "robot_mode",
                              "state", "health", "age_ms", "received_at_ms", "timestamp_ms", "timestamp_source",
                              "sources"}
        assert set(frame["sources"]) == expected_sources
        rows = [row for group in GROUPS for row in data[group]]
        for row in rows:
            assert set(row) == {"name", "online", "enabled", "error", "error_code"}
        for field in ("online", "enabled", "error", "error_code"):
            assert len(frame[field]) == 20 and frame[field] == [row[field] for row in rows]
        assert frame["offline_joints"] == [3]
        assert frame["disabled_joints"] == [i for i in range(20) if i != 11]
        assert frame["fault_count"] == 2
        assert frame["motor_errors"] == [{"joint_index": 14, "name": "body_joint_1", "code": 0},
                                         {"joint_index": 19, "name": "head_joint_2", "code": 35}]
        assert frame["ethercat_slave_count"] == 2 and frame["ethercat_all_op"] is True
        assert frame["robot_mode"] == 5 and frame["powered_mask"] == 0
        assert frame["health"] == "fault"

    async def test_motor_mapping_and_zero_readings(self):
        ws = await self.start_card()
        await self.feed(ws)
        data = self.call("read")["data"]
        assert all(s["state"] == "online" for s in data["sources"].values())
        assert data["age_ms"] == data["sources"][SERVO]["age_ms"]
        assert data["received_at_ms"] == data["sources"][SERVO]["received_at_ms"]
        assert data["all_online"] is True and data["all_enabled"] is False
        assert data["fault_count"] == data["hardware_fault_code"] == data["powered_mask"] == 0
        assert data["hardware_fault_message"] == "" and data["robot_mode"] == 5
        assert data["ethercat_all_op"] is True and data["ethercat_slave_count"] == 2
        assert data["health"] == "ok"  # all axes disabled while unpowered is not a fault
        assert data["sources"][ETHERCAT]["event_driven"] is True
        assert data["left_arm"][0] == {
            "name": "left_joint_1",
            "online": True, "enabled": False, "error": False, "error_code": 0}
        for group, names in GROUPS.items():
            assert [row["name"] for row in data[group]] == list(names)
        banks = self.frames[SERVO]["params"]
        banks["body"]["error_code"] = [101, 102, 103, 104, 199, 199]
        banks["extend"]["error_code"] = [201, 202, 299, 299, 299, 299]
        await ws.send_json(self.frames[SERVO])
        await until(lambda: self.card.payload()["fault_count"] == 6)
        data = self.card.payload()
        assert [m["error_code"] for m in data["waist"]] == [101, 102, 103, 104]
        assert [m["error_code"] for m in data["head"]] == [201, 202]

    async def test_faults_count_physical_axes_once_and_check_both_bus_sources(self):
        ws = await self.start_card()
        banks = self.frames[SERVO]["params"]
        for bank in banks.values():
            bank["enable"] = bank["online"].copy()
        banks["left_arm"]["error"][0] = True
        banks["left_arm"]["error_code"][0] = 11
        banks["body"]["error"][3] = True
        banks["extend"]["error_code"][1] = 22
        banks["extend"]["online"][0] = False
        banks["body"]["error_code"][4] = banks["extend"]["error_code"][5] = 99
        self.frames[HARDWARE]["params"].update(fault_code=32, fault_message="Bus fault",
                                               is_hardware_error=True, hardware_error_code=41)
        self.frames[ETHERCAT]["params"]["slaves"][1]["al_state"] = 4
        await self.feed(ws)
        data = self.card.payload()
        assert data["state"] == "online" and data["fault_count"] == 3
        assert data["all_enabled"] is True and data["all_online"] is False
        assert data["head"][0]["online"] is False and data["head"][1]["error_code"] == 22
        assert data["waist"][3]["error"] is True and data["waist"][3]["error_code"] == 0
        assert data["hardware_fault_code"] == 32 and data["hardware_fault_message"] == "Bus fault"
        assert data["hardware_error_code"] == 41 and data["is_hardware_error"] is True
        assert data["ethercat_all_op"] is False and data["health"] == "fault"
        self.frames[HARDWARE]["params"]["is_all_op"] = False
        self.frames[ETHERCAT]["params"]["slaves"][1]["al_state"] = 8
        self.frames[SYSTEM]["params"]["powered_mask"] = 1
        await self.feed(ws)
        await until(lambda: self.card.payload()["powered_mask"] == 1)
        assert self.card.payload()["ethercat_all_op"] is False

    async def test_malformed_frames_invalidate_only_their_source(self):
        ws = await self.start_card()
        await self.feed(ws)
        for topic, path, bad_value, output in (
            (SERVO, ("body", "online"), [True] * 5, "fault_count"),
            (SERVO, ("extend", "error_code", 0), True, "all_online"),
            (HARDWARE, ("is_all_op",), 1, "hardware_fault_code"),
            (ETHERCAT, ("slave_count",), 3, "ethercat_slave_count"),
            (ETHERCAT, ("slaves", 1, "position"), 0, "ethercat_slave_count"),
            (SYSTEM, ("robot_mode",), False, "powered_mask"),
        ):
            with self.subTest(topic=topic, path=path):
                broken = copy.deepcopy(self.frames[topic])
                parent = broken["params"]
                for key in path[:-1]:
                    parent = parent[key]
                parent[path[-1]] = bad_value
                await ws.send_json(broken)
                await until(lambda: self.card.payload()["sources"][topic]["state"] == "invalid")
                data = self.card.payload()
                assert data[output] is None
                assert data["head"][0]["online"] is (None if topic == SERVO else True)
                assert data["state"] == ("invalid" if topic == SERVO else "online")
                assert (data["received_at_ms"] is None) == (topic == SERVO)
                await self.feed(ws)

    async def test_stale_topics_are_null_while_other_data_is_live(self):
        ws = await self.start_card()
        await self.feed(ws)
        silent = (SERVO, ETHERCAT)
        deadline = asyncio.get_running_loop().time() + 4
        while self.card.payload()["sources"][SERVO]["state"] != "stale":
            assert asyncio.get_running_loop().time() < deadline
            for topic, message in self.frames.items():
                if topic not in silent:
                    await ws.send_json(message)
            await ws.send_json({"jsonrpc": "2.0", "method": "heartbeat"})
            await asyncio.sleep(0.03)
        data = self.card.payload()
        assert data["state"] == "stale" and data["age_ms"] >= 400
        assert data["left_arm"][0]["online"] is None and data["waist"][0]["error_code"] is None
        # The inventory is event-driven: still valid although it was sent only once.
        assert data["ethercat_all_op"] is True and data["ethercat_slave_count"] == 2
        assert data["fault_count"] is None and data["hardware_fault_code"] == 0 and data["robot_mode"] == 5
        assert data["health"] == "unknown"
        frame = self.canvas_frame()
        assert frame["online"] == frame["error_code"] == [None] * 20
        assert frame["offline_joints"] is frame["disabled_joints"] is frame["motor_errors"] is None
        await self.feed(ws)

    async def test_inventory_sent_once_stays_valid_while_connected(self):
        # iNex sends the slave list on subscribe only; it must not age out like periodic topics.
        ws = await self.start_card()
        await self.feed(ws)
        loop = asyncio.get_running_loop()
        end = loop.time() + 1.0  # well past stale_timeout_s=0.4
        while loop.time() < end:
            for topic in (SERVO, HARDWARE, SYSTEM):
                await ws.send_json(self.frames[topic])
            await asyncio.sleep(0.03)
        data = self.call("read")["data"]
        assert data["state"] == "online" and data["age_ms"] < 400
        assert data["sources"][ETHERCAT]["state"] == "online" and data["sources"][ETHERCAT]["age_ms"] >= 900
        assert data["ethercat_slave_count"] == 2 and data["ethercat_all_op"] is True
        assert self.canvas_frame()["ethercat_slave_count"] == 2
        self.frames[HARDWARE]["params"]["is_all_op"] = False
        await ws.send_json(self.frames[HARDWARE])
        await until(lambda: self.card.payload()["ethercat_all_op"] is False)

    async def test_controller_flag_alone_reports_bus_state(self):
        ws = await self.start_card()
        for topic in (SERVO, HARDWARE, SYSTEM):
            await ws.send_json(self.frames[topic])
        await until(lambda: self.card.payload()["hardware_fault_code"] == 0)
        data = self.card.payload()
        assert data["ethercat_slave_count"] is None and data["ethercat_all_op"] is True

    async def test_stop_does_not_block_the_shared_executor(self):
        ws = await self.start_card()
        await self.feed(ws)
        tick = self.node.create_timer.call_args.args[1]
        original = self.card._feedback.stop
        def slow_stop():
            import time
            time.sleep(0.6)
            original()
        self.card._feedback.stop = slow_stop
        stopping = asyncio.ensure_future(asyncio.to_thread(self.call, "stop"))
        await asyncio.sleep(0.1)
        loop = asyncio.get_running_loop()
        started = loop.time()
        await asyncio.to_thread(tick)
        assert loop.time() - started < 0.2
        assert (await stopping)["state"] == "idle"

    async def test_disconnect_and_reconnect_start_with_empty_cache(self):
        ws = await self.start_card()
        await self.feed(ws)
        await ws.close()
        await until(lambda: self.card.payload()["state"] == "reconnecting")
        assert_no_readings(self.card.payload())
        await until(lambda: len(self.requests) == 2 * len(TOPICS))
        ws = self.sockets[1]
        await ws.send_json(self.frames[SERVO])
        await until(lambda: self.card.payload()["all_online"] is True)
        data = self.card.payload()
        assert data["state"] == "online" and data["head"][0]["online"] is True
        assert data["hardware_fault_code"] is None and data["age_ms"] is not None
        await self.feed(ws)
        assert self.requests == self.subscriptions * 2

    async def test_full_silence_reopens_the_subscription(self):
        ws = await self.start_card()
        await self.feed(ws)
        await until(lambda: len(self.requests) == 2 * len(TOPICS))
        assert ws.closed and self.card.payload()["state"] == "waiting"
        assert_no_readings(self.card.payload())
        await self.feed(self.sockets[1])
