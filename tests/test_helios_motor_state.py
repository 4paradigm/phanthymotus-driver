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
from rokae.helios.motor_feedback import ETHERCAT, HARDWARE, JOINTS, SCOPE, SERVO, SYSTEM, TOPICS
from rokae.helios.motor_state import HeliosMotorState
from test_helios_joints import frame as joint_frame
from test_helios_torque import scope_frame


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
    frames = {JOINTS: joint_frame(), SCOPE: scope_frame()}
    for topic, params in data.items():
        frames[topic] = {"jsonrpc": "2.0", "method": topic, "params": params}
    return frames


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
        self.table_pub = Mock()
        self.signals_pub = Mock()
        self.node.create_publisher.side_effect = [self.table_pub, self.signals_pub]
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
        assert info["topic_out"] == [
            {"topic": "/test_helios/state/motors/table", "format": "data/json"},
            {"topic": "/test_helios/state/motors", "format": "data/json"},
        ]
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
        publisher = self.signals_pub
        timer.cancel.assert_called_once()
        tick()
        publisher.publish.assert_not_called()
        self.table_pub.publish.assert_not_called()
        assert self.sockets == []

        ws = await self.start_card()
        self.call("start")
        await self.feed(ws)
        tick()
        data = json.loads(publisher.publish.call_args.args[0].data)
        assert data["state"] == "online"
        grouped = self.call("read")["data"]
        signals = {"position_rad": "q", "velocity_rad_s": "dq", "torque_nm": "tau",
                   "gravity_torque_nm": "gravity_tau", "online": "online", "enabled": "enabled",
                   "error": "error", "error_code": "error_code"}
        rows = [row for group in GROUPS for row in grouped[group]]
        expected = {f"motor_{i:02d}_{row['name']}_{signal}": row[field]
                    for i, row in enumerate(rows) for signal, field in signals.items()}
        assert {k: v for k, v in data.items() if k.startswith("motor_")} == expected
        assert all(not isinstance(v, (list, dict)) for v in data.values())
        assert data["source_joint_state_state"] == "online"
        timer.reset.assert_called_once()
        with self.assertRaises(ValueError):
            self.call("config", state_url="http://invalid.local/ws")
        assert self.card.payload()["state"] == "online"

        assert (await asyncio.to_thread(self.call, "stop"))["state"] == "idle"
        await until(lambda: ws.closed)
        idle = json.loads(publisher.publish.call_args.args[0].data)
        assert idle["state"] == "idle"
        assert all(idle[k] is None for k in expected)
        assert_no_readings(self.call("read")["data"])
        publications = publisher.publish.call_count
        table_publications = self.table_pub.publish.call_count
        tick()
        assert publisher.publish.call_count == publications
        assert self.table_pub.publish.call_count == table_publications
        await self.start_card()
        assert self.card.payload()["state"] == "waiting"
        assert_no_readings(self.card.payload())

    async def test_canvas_table_keeps_all_rows_and_columns_across_updates(self):
        ws = await self.start_card()
        tick = self.node.create_timer.call_args.args[1]
        names = [name for group in GROUPS.values() for name in group]
        columns = ["name", "q", "dq", "tau", "gravity_tau", "online", "enabled", "error", "error_code"]

        def table_rows():
            frame = json.loads(self.table_pub.publish.call_args.args[0].data)
            # Core only renders a live table for one top-level array of records.
            assert list(frame) == ["motors"]
            rows = frame["motors"]
            assert [row["name"] for row in rows] == names
            assert all(list(row) == columns for row in rows)
            return rows

        tick()
        assert all(row["q"] is None for row in table_rows())
        await self.feed(ws)
        tick()
        grouped = self.call("read")["data"]
        assert table_rows() == [row for group in GROUPS for row in grouped[group]]
        self.frames[JOINTS]["params"]["pos"]["waist"][0] = 0.875
        await ws.send_json(self.frames[JOINTS])
        await until(lambda: self.card.payload()["waist"][0]["q"] == 0.875)
        tick()
        rows = table_rows()
        assert rows[14]["q"] == 0.875 and rows[19]["gravity_tau"] is None
        await asyncio.to_thread(self.call, "stop")
        assert all(row[field] is None for row in table_rows() for field in columns[1:])

    async def test_motor_mapping_and_zero_readings(self):
        ws = await self.start_card()
        self.frames[SCOPE]["params"]["left_arm"][0] = -2.5
        await self.feed(ws)
        data = self.call("read")["data"]
        assert all(s["state"] == "online" for s in data["sources"].values())
        motor_sources = [data["sources"][topic] for topic in (JOINTS, SCOPE, SERVO)]
        assert data["age_ms"] == max(s["age_ms"] for s in motor_sources)
        assert data["received_at_ms"] == min(s["received_at_ms"] for s in motor_sources)
        assert data["all_online"] is True and data["all_enabled"] is False
        assert data["fault_count"] == data["hardware_fault_code"] == data["powered_mask"] == 0
        assert data["hardware_fault_message"] == "" and data["robot_mode"] == 5
        assert data["ethercat_all_op"] is True and data["ethercat_slave_count"] == 2
        assert data["left_arm"][0] == {
            "name": "left_joint_1", "q": 0.1, "dq": 0.02, "tau": -2.5,
            "gravity_tau": self.frames[SCOPE]["params"]["left_arm_gravity"][0],
            "online": True, "enabled": False, "error": False, "error_code": 0}
        for group, names in GROUPS.items():
            assert [row["name"] for row in data[group]] == list(names)
        assert data["head"][1]["gravity_tau"] is None
        assert data["head"][1]["tau"] == 0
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
        assert data["ethercat_all_op"] is False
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
            (ETHERCAT, ("slave_count",), 3, "ethercat_all_op"),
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
                assert data[output] is None and data["left_arm"][0]["q"] == 0.1
                assert data["state"] == ("invalid" if topic == SERVO else "online")
                assert (data["received_at_ms"] is None) == (topic == SERVO)
                await self.feed(ws)

    async def test_stale_topics_are_null_while_other_data_is_live(self):
        ws = await self.start_card()
        await self.feed(ws)
        silent = (SCOPE, ETHERCAT)
        deadline = asyncio.get_running_loop().time() + 4
        while any(self.card.payload()["sources"][t]["state"] != "stale" for t in silent):
            assert asyncio.get_running_loop().time() < deadline
            for topic, message in self.frames.items():
                if topic not in silent:
                    await ws.send_json(message)
            await ws.send_json({"jsonrpc": "2.0", "method": "heartbeat"})
            await asyncio.sleep(0.03)
        data = self.card.payload()
        assert data["state"] == "stale" and data["age_ms"] >= 400
        assert data["left_arm"][0]["tau"] is None and data["waist"][0]["gravity_tau"] is None
        assert data["ethercat_all_op"] is None and data["ethercat_slave_count"] is None
        assert data["fault_count"] == 0 and data["hardware_fault_code"] == 0 and data["head"][0]["q"] == 0.1
        await self.feed(ws)

    async def test_expired_inventory_does_not_age_fresh_motor_data(self):
        ws = await self.start_card()
        await self.feed(ws)
        async def refresh_motors():
            while self.card.payload()["sources"][ETHERCAT]["state"] != "stale":
                for topic in (JOINTS, SCOPE, SERVO, HARDWARE, SYSTEM):
                    await ws.send_json(self.frames[topic])
                await asyncio.sleep(0.03)
        await asyncio.wait_for(refresh_motors(), timeout=4)
        tick = self.node.create_timer.call_args.args[1]
        tick()
        data = json.loads(self.signals_pub.publish.call_args.args[0].data)
        assert data["state"] == "online" and data["age_ms"] < 400
        assert data["source_hardware_ethercat_slaves_status_state"] == "stale"
        assert data["source_hardware_ethercat_slaves_status_age_ms"] >= 400
        assert data["ethercat_slave_count"] is None and data["ethercat_all_op"] is None
        assert data["motor_19_head_joint_2_position_rad"] == 0.2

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
        assert data["state"] == "waiting" and data["head"][0]["q"] is None
        assert data["hardware_fault_code"] is None and data["age_ms"] is None
        await self.feed(ws)
        assert self.requests == self.subscriptions * 2

    async def test_full_silence_reopens_the_subscription(self):
        ws = await self.start_card()
        await self.feed(ws)
        await until(lambda: len(self.requests) == 2 * len(TOPICS))
        assert ws.closed and self.card.payload()["state"] == "waiting"
        assert_no_readings(self.card.payload())
        await self.feed(self.sockets[1])
