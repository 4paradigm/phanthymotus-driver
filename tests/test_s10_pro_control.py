from __future__ import annotations

import importlib.util
import hashlib
import ipaddress
import json
import math
import shutil
import socket
import ssl
import struct
import subprocess
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from deep_robotics.s10_pro.basic_server import (
    DEFAULT_TLS_SHA256_FINGERPRINT,
    HEADER,
    MAX_ASDU,
    SYNC,
    BasicServerClient,
    StreamDecoder,
    decode_frame,
    encode_frame,
)


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "s10_pro"


def _load_device(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    # The camera cards read their saved undistort switch from the host data
    # directory; a robot or dev box that has one must not change these results.
    monkeypatch.setenv("S10_CAMERA_UNDISTORT_CONFIG",
                       str(Path(tempfile.mkdtemp()) / "camera_undistort.json"))
    spec = importlib.util.spec_from_file_location("s10_pro_device_for_test", DRIVER / "device.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class NavigationFeedback:
    def report_navigation(self, mode, gait):
        self.report_time = time.monotonic()
        basic = {"Gait": gait, "MotionState": 17}
        if mode is not None:
            basic["ControlUsageMode"] = mode
        self.reports["1048676:15728640"] = {"PatrolDevice": {"Items": {"BasicStatus": basic}}}

    def echo_navigation(self, items):
        if "Mode" in items or "GaitParam" in items:
            basic = self.reports["1048676:15728640"]["PatrolDevice"]["Items"]["BasicStatus"]
            self.report_navigation(items.get("Mode", basic.get("ControlUsageMode")),
                                   items.get("GaitParam", basic["Gait"]))


class FakeNative(NavigationFeedback):
    def __init__(self, config):
        self.config = config
        self.calls = []
        self.reports = {}
        self.report_navigation(0, 0x1001)

    def snapshot(self):
        return {"reports": self.reports, "report_received_at": {"1048676:15728640": self.report_time},
                "connected": True, "last_error": None}

    def request(self, *args, **kwargs):
        self.calls.append((args, kwargs))
        if len(args) > 1 and args[1] == 0x00100001:
            return {"PatrolDevice": {"Items": {"NavigationState": "completed"}}}
        return {"state": "sent"}

    def send(self, *args, **kwargs):
        self.calls.append((args, kwargs))
        self.echo_navigation(args[2])
        return {"state": "sent"}

    def start(self):
        pass


def test_pro_config_registers_navigation_and_matches_marketplace_cards(monkeypatch):
    device = _load_device(monkeypatch)
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    driver = yaml.safe_load((DRIVER / "driver.yaml").read_text())
    monkeypatch.setattr(device, "BasicServerClient", FakeNative)

    plugins = device.build_plugins(config)
    card_names = {card["name"] for card in driver["cards"]}

    assert config["model_variant"] == "pro"
    assert "controlled_spatial" in card_names
    assert {"head_light", "tail_light"} <= card_names
    assert "light" not in card_names
    assert "loco" in card_names and "motion" not in card_names
    assert {"imu", "loco_state", "joints", "joint_state", "battery"} <= card_names
    assert "state" not in card_names
    assert "errors" not in card_names
    assert {"camera_rear", "camera_left", "camera_front", "camera_right"} <= card_names
    assert "device" not in card_names
    assert not card_names.intersection({"motion_info", "native_basic_status", "native_device_status", "hard_estop", "charge_status"})
    assert not any(plugin.__class__.__name__ == "S10NavigationPlugin" for plugin in plugins)
    assert config["mcp_port"] == driver["port"] == 15745
    assert config["mcp_port"] != yaml.safe_load((ROOT / "agibot/AimDK_X2/driver.yaml").read_text())["port"]
    dockerfile = (DRIVER / "Dockerfile").read_text()
    assert "15745" in dockerfile
    assert "COPY --from=drdds-builder /s10_pro_ws/install/" in dockerfile
    assert "rm -rf build log src" in dockerfile


def test_standard_state_cards_read_native_reports(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    native.reports = {
        "1048577:15728640": {"PatrolDevice": {"Items": {
            "MotionStatus": {"AccX": 1, "Roll": 2},
            "MotorStatus": {"Joint": [{"q": 0.25}], "Motor": [{"q": 0.25, "dq": 0.1}]},
        }}},
        "1048578:15728640": {"PatrolDevice": {"Items": {"BatteryList": [{"SOC": 88}]}}},
        "1048676:15728640": {"PatrolDevice": {"Items": {"BasicStatus": {"Gait": 3, "HES": 0}}}},
    }
    plugin = device.S10StatePlugin(native)
    assert plugin.dispatch("imu", {"_tool_name": "imu"})["acceleration_m_s2"][0] == 1
    skeleton = plugin.dispatch("joints", {"_tool_name": "joints"})
    assert skeleton["format"] == "sensor/skeleton"
    assert skeleton["joint_count"] == 16
    assert len(skeleton["joints"]) == 16
    assert skeleton["joints"][0] == {
        "idx": 0, "name": "fl_hipx_joint",
        "q": pytest.approx(0.25 + math.radians(device.JOINT_OFFSETS_DEG[0])
                            - device.MODEL_REFERENCE_ANGLES[0]),
        "dq": None, "tau": None, "temperature": None,
    }
    assert plugin.dispatch("joint_state", {"_tool_name": "joint_state"})["Motor"][0]["dq"] == 0.1
    assert plugin.dispatch("loco_state", {"_tool_name": "loco_state"})["basic_state"] == {"Gait": 3, "HES": 0}
    assert plugin.dispatch("battery", {"_tool_name": "battery"}) == {"batteries": [{"SOC": 88}]}


def test_s10_camera_info_exposes_vendor_body_mount_positions(monkeypatch):
    device = _load_device(monkeypatch)
    topics = {
        "camera_front": {"topic": "/s10_pro/camera_front", "format": "image/jpeg"},
        "camera_rear": {"topic": "/s10_pro/camera_rear", "format": "image/jpeg"},
        "camera_left": {"topic": "/s10_pro/camera_left", "format": "image/jpeg"},
        "camera_right": {"topic": "/s10_pro/camera_right", "format": "image/jpeg"},
    }
    plugin = device.S10StatePlugin(FakeNative({}), SimpleNamespace(topics=topics))
    expected = {
        "camera_front": [0.27065, 0.0, 0.04673],
        "camera_rear": [-0.27065, 0.0, 0.04670],
        "camera_left": [0.0, 0.06480, 0.05990],
        "camera_right": [0.0, -0.06480, 0.05990],
    }
    for camera, position in expected.items():
        info = plugin.dispatch("info", {"_tool_name": camera})["camera_info"][0]
        assert info["schema"] == "motus.camera/1"
        assert info["topic"] == topics[camera]["topic"]
        assert info["width"] == 640
        assert info["height"] == 360
        assert info["vendor"]["mounting"]["frame_id"] == "body"
        assert info["vendor"]["mounting"]["position_m"] == position
        assert info["vendor"]["mounting"]["orientation_xyzw"] is None
        assert info["vendor"]["mounting"]["source"] == "vendor-spec"
        assert info["vendor"]["mounting"]["intrinsics_range"]["fx"] == [579.0, 639.0]
        assert info["vendor"]["mounting"]["intrinsics_range"]["cx"] == [750.0, 850.0]
        assert info["distortion_model"] == "pinhole"
        assert info["K"][0] > 300 and info["D"] == [0.] * 5
        assert info["source"] == "measured"
        assert "deeprobotics/s10_pro/undistort" in info["pipeline"]
        assert info["vendor"]["undistortion"]["state"] == "rectified"
def test_actuator_start_surfaces_tls_reboot_requirement_to_frontend(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})

    def require_reboot():
        raise RuntimeError("配置已保存，重启服务失败，请重启机器狗使配置生效")

    native.ensure_plaintext_transport = require_reboot
    motion = device.S10MotionPlugin(native)
    light = device.S10SingleLightPlugin(native, "head")
    servo = device.S10LocoServoPlugin(native, ros2=object(), motion=motion)
    navigation = device.S10NavigationPlugin(native)
    charging = device.S10ChargePlugin(native)
    expected = {
        "state": "error",
        "message": "配置已保存，重启服务失败，请重启机器狗使配置生效",
    }

    assert motion.dispatch("start", {}) == expected
    assert light.dispatch("start", {}) == expected
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    monkeypatch.setattr("loco_servo.CoreSubscriber", lambda *_args: SimpleNamespace(stop=lambda: None))
    result = servo.dispatch("start", {"input_topic": "/control/velocity", "dry_run": False, "confirm": True})
    assert result["state"] == "error" and expected["message"] in result["message"]
    assert navigation.dispatch("start", {}) == expected
    assert charging.dispatch("start", {}) == expected
    assert not motion._thread.is_alive()


def test_s10_plugins_return_none_for_unknown_actions(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugins = [
        device.S10ModelPlugin(),
        device.S10MotionPlugin(native),
        device.S10NavigationPlugin(native),
        device.S10SingleLightPlugin(native, "head"),
        device.S10ChargePlugin(native),
    ]
    for plugin in plugins:
        assert plugin.dispatch("unknown_action", {}) is None


def test_state_cards_expose_core_topics_when_ros_nodes_are_present(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    nodes = type("Nodes", (), {"topics": {
        "imu": {"topic": "/robot/state/imu", "format": "data/json"},
        "joints": {"topic": "/robot/joints", "format": "sensor/skeleton"},
        "joint_state": {"topic": "/robot/joint_state", "format": "data/json"},
        "loco_state": {"topic": "/robot/loco_state", "format": "data/json"},
        "battery": {"topic": "/robot/battery", "format": "data/json"},
        "lidar_cloud": {"topic": "/robot/lidar_cloud", "format": "sensor/pointcloud"},
        "lidar_map": {"topic": "/robot/lidar_map", "format": "sensor/pointcloud"},
    }, "stream_status": lambda _self: {"imu": {"received": 0, "published": 0}}})()
    plugin = device.S10StatePlugin(native, nodes)
    tools = {item["name"]: item for item in plugin.get_tools()}
    assert "state" not in tools
    assert tools["joints"]["topic_out"] == [{"topic": "/robot/joints", "format": "sensor/skeleton"}]
    assert plugin.dispatch("info", {"_tool_name": "imu"})["topic_out"][0]["topic"] == "/robot/state/imu"
    assert plugin.dispatch("start", {"_tool_name": "imu"})["topic_out"][0]["topic"] == "/robot/state/imu"
    assert plugin.dispatch("start", {"_tool_name": "joints"})["topic_out"][0]["format"] == "sensor/skeleton"
    assert plugin.dispatch("info", {"_tool_name": "lidar_cloud"})["topic_out"][0]["format"] == "sensor/pointcloud"
    assert plugin.dispatch("info", {"_tool_name": "lidar_map"})["topic_out"][0]["format"] == "sensor/pointcloud"


@pytest.fixture
def s10_ros(monkeypatch):
    device = _load_device(monkeypatch)

    class FakePublisher:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    class FakeNode:
        def __init__(self, name, context):
            self.name = name
            self.context = context
            self.publishers = {}
            self.subscriptions = {}
            self.subscription_groups = {}

        def create_publisher(self, _msg_type, topic, _depth):
            publisher = FakePublisher()
            self.publishers[topic] = publisher
            return publisher

        def create_subscription(self, _msg_type, topic, callback, _depth, callback_group=None):
            self.subscriptions[topic] = callback
            self.subscription_groups[topic] = callback_group

        def create_timer(self, *_args):
            return object()

        def get_topic_names_and_types(self):
            return [
                ("/s10/front/image", ["sensor_msgs/msg/Image"]),
                ("/s10/rear/image/compressed", ["sensor_msgs/msg/CompressedImage"]),
                ("/s10/left/image", ["sensor_msgs/msg/Image"]),
                ("/s10/right/image", ["sensor_msgs/msg/Image"]),
                ("/s10/depth", ["sensor_msgs/msg/PointCloud2"]),
            ]

        def destroy_node(self):
            self.subscriptions.clear()

    class Executor:
        def add_node(self, _node):
            pass

        def spin_once(self, timeout_sec=None):
            pass

    class String:
        def __init__(self):
            self.data = ""

    class UInt8MultiArray:
        def __init__(self):
            self.data = []

    class Imu: pass
    class PointCloud2: pass
    class CompressedImage:
        def __init__(self):
            self.header = SimpleNamespace(frame_id="", stamp=SimpleNamespace(sec=0, nanosec=0))
            self.format = ""
            self.data = []
    class JointsData: pass
    class BatteryData: pass
    class MotionInfo: pass

    ros_node = ModuleType("rclpy.node")
    ros_node.Node = FakeNode
    exceptions = ModuleType("rclpy.exceptions")
    exceptions.InvalidHandle = type("InvalidHandle", (Exception,), {})
    callback_groups = ModuleType("rclpy.callback_groups")
    callback_groups.MutuallyExclusiveCallbackGroup = type(
        "MutuallyExclusiveCallbackGroup", (), {})
    qos_module = ModuleType("rclpy.qos")
    qos_module.qos_profile_sensor_data = object()
    class ReliabilityPolicy:
        RELIABLE = 1
        BEST_EFFORT = 2
    class DurabilityPolicy:
        VOLATILE = 2
    class HistoryPolicy:
        KEEP_LAST = 1
    class QoSProfile:
        def __init__(self, **kwargs): self.kwargs = kwargs
    qos_module.ReliabilityPolicy = ReliabilityPolicy
    qos_module.DurabilityPolicy = DurabilityPolicy
    qos_module.HistoryPolicy = HistoryPolicy
    qos_module.QoSProfile = QoSProfile
    sensor_msg = ModuleType("sensor_msgs.msg")
    sensor_msg.Imu, sensor_msg.PointCloud2 = Imu, PointCloud2
    sensor_msg.CompressedImage = CompressedImage
    standard_msg = ModuleType("std_msgs.msg")
    standard_msg.String, standard_msg.UInt8MultiArray = String, UInt8MultiArray
    drdds_msg = ModuleType("drdds.msg")
    drdds_msg.JointsData, drdds_msg.BatteryData, drdds_msg.MotionInfo = JointsData, BatteryData, MotionInfo
    for module_name, module in {
        "rclpy.node": ros_node, "rclpy.callback_groups": callback_groups, "rclpy.exceptions": exceptions,
        "rclpy.qos": qos_module, "sensor_msgs.msg": sensor_msg,
        "std_msgs.msg": standard_msg, "drdds.msg": drdds_msg,
    }.items():
        monkeypatch.setitem(__import__("sys").modules, module_name, module)

    class FakeBridge:
        def __init__(self, *_args):
            self.publishers = {}
        def create_publisher(self, lane, topic, _msg_type, **kwargs):
            publisher = FakePublisher()
            publisher.queue_settings = kwargs
            self.publishers[lane] = publisher
            return publisher
        def stats(self, _lane):
            return {"enqueued": 1, "dropped": 0, "alive": True}
        def stop(self):
            pass

    class FakeMediaWorkers:
        def __init__(self, on_result):
            self.on_result = on_result
            self.rtsp_sources = {}
            self.started_calls = []
            self.stopped_calls = []
        def add_lidar(self, _lane):
            pass
        def add_rtsp_camera(self, lane, url):
            self.rtsp_sources[lane] = url
            self.started_calls.append(lane)
            return True
        def stop_rtsp_camera(self, lane):
            self.rtsp_sources.pop(lane, None)
            self.stopped_calls.append(lane)
        def rtsp_running(self, lane):
            return lane in self.rtsp_sources
        def restart_rtsp_camera(self, lane):
            pass
        def submit(self, lane, job):
            header, fields, bigendian, width, height, row_step, point_step, data = job
            packet = device.encode_pointcloud(fields, bigendian, width, height,
                                              row_step, point_step, data)
            self.on_result(lane, header, packet)
            return True
        def rtsp_alive(self, lane):
            return lane in self.rtsp_sources
        def is_alive(self, _lane):
            return True
        def close(self):
            pass

    monkeypatch.setattr(device, "CoreBridge", FakeBridge)
    monkeypatch.setattr(device, "MediaWorkers", FakeMediaWorkers)

    ros2 = SimpleNamespace(
        ctx_robot=object(), ctx_core=object(),
        executor_robot=Executor(), executor_core=Executor(), _threads=[],
    )
    return device, ros2


def test_robot_ros_samples_are_forwarded_to_agent_core(s10_ros, monkeypatch):
    device, ros2 = s10_ros
    camera_rtsp = {
        "camera_front": "rtsp://10.21.33.103:8554/video4",
        "camera_rear": "rtsp://10.21.33.103:8554/video0",
        "camera_left": "rtsp://10.21.33.103:8554/video2",
        "camera_right": "rtsp://10.21.33.103:8554/video6",
    }
    nodes = device.S10Nodes({"camera_rtsp": camera_rtsp, "media_workers": True}, "robot", ros2)
    callbacks = nodes.robot.subscriptions
    assert nodes.topics["imu"]["topic"] == "/robot/state/imu"
    assert "/s10/depth" in callbacks
    assert "/s10/depth" in nodes._lidar_topics

    imu = SimpleNamespace(linear_acceleration=SimpleNamespace(x=1.0, y=2.0, z=3.0))
    callbacks["/IMU"](imu)
    imu_payload = json.loads(nodes.publishers["imu"].messages[-1].data)
    assert imu_payload["linear_acceleration"]["z"] == 3.0

    joints = [SimpleNamespace(position=index, velocity=0.1, torque=0.2, motion_temp=30.0)
              for index in range(16)]
    callbacks["/JOINTS_DATA_10HZ"](SimpleNamespace(data=SimpleNamespace(joints_data=joints)))
    skeleton = json.loads(nodes.publishers["joints"].messages[-1].data)
    full_joint_state = json.loads(nodes.publishers["joint_state"].messages[-1].data)
    assert skeleton["format"] == "sensor/skeleton"
    assert skeleton["joint_count"] == 16
    assert skeleton["joints"][0]["name"] == "fl_hipx_joint"
    assert skeleton["joints"][15]["q"] == -15
    assert nodes.robot.subscriptions["/IMU"]
    assert next(iter(nodes.robot.subscriptions.values()))
    assert full_joint_state["fr_hipx_joint_q"] == 4

    callbacks["/BATTERY_DATA"](SimpleNamespace(data=[
        SimpleNamespace(voltage=0, current=0, cells=[0, 0]),
        SimpleNamespace(voltage=52000, current=0, cells=[3700, 3800],
                        serial=[0, 0, 0], battery_level=87),
    ]))
    battery = json.loads(nodes.publishers["battery"].messages[-1].data)
    assert battery == {
        "battery_1": {"voltage": 52000, "current": 0,
                      "cells": [3700, 3800], "battery_level": 87},
        "zero_placeholders": {
            "battery_0": {"all_zero": True},
            "battery_1_serial": {"all_zero": True, "length": 3},
        },
    }

    delayed_stamp_ms = int(time.time() * 1000) - 900
    delayed_sec, delayed_ms = divmod(delayed_stamp_ms, 1000)
    callbacks["/MOTION_INFO"](SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(
            sec=delayed_sec, nanosec=delayed_ms * 1_000_000)),
        data=SimpleNamespace(vel_x=0.3, vel_y=0.0)))
    loco_state = json.loads(nodes.publishers["loco_state"].messages[-1].data)
    assert loco_state["vel_x"] == 0.3
    odom = json.loads(nodes.publishers["odom"].messages[-1].data)
    assert odom["twist"] == [0.3, 0.0, None, None, None, None]
    assert odom["stamp_ms"] == delayed_stamp_ms
    assert odom["vendor"]["stamp_source"] == "robot"
    assert nodes.topics["odom"] == {"topic": "/robot/state/odom", "format": "state/odom"}
    state_card = device.S10StatePlugin(FakeNative({}), nodes)
    loco_definition = next(card for card in state_card.get_tools() if card["name"] == "loco_state")
    assert loco_definition["topic_out"] == [{"topic": "/robot/loco_state", "format": "data/json"}]
    odom_definition = next(card for card in state_card.get_tools() if card["name"] == "odom")
    assert odom_definition["topic_out"] == [
        nodes.topics["odom"], {"topic": "/robot/state/odometry", "format": "data/json"}]

    # An unsynchronized robot clock uses the receipt of each new MotionInfo.
    # Navi can use these sample times without a separate component timestamp.
    with monkeypatch.context() as clock:
        for received_ms, vx in ((1_795_000_000_000, .15), (1_795_000_000_100, .18)):
            clock.setattr(time, "time", lambda: received_ms / 1000)
            callbacks["/MOTION_INFO"]({
                "header": {"stamp": {"sec": 1_795_000_093, "nanosec": 0}},
                "data": {"vel_x": vx, "vel_y": .02, "vel_yaw": .03},
            })
            odom = json.loads(nodes.publishers["odom"].messages[-1].data)
            assert odom["schema"] == "motus.odom/1" and odom["frame"] == "body"
            assert odom["stamp_ms"] == received_ms and odom["vendor"]["stamp_source"] == "received"
            assert odom["twist"] == [vx, .02, None, None, None, .03] and odom["pose"] is None

    nodes._handle_media_result("camera_rear", None, b"\xff\xd8jpeg\xff\xd9")
    camera_output = nodes.camera_publishers["camera_rear"].messages[-1]
    assert camera_output.format == "jpeg"
    assert bytes(camera_output.data) == b"\xff\xd8jpeg\xff\xd9"
    assert nodes.front_camera_frame() is None
    nodes._handle_media_result('camera_front', None, b'front-jpeg')
    generation, received, jpeg = nodes.front_camera_frame()
    assert generation == nodes.camera_undistortion.generation('camera_front')
    assert 0 <= time.monotonic() - received < .35
    assert jpeg == b'front-jpeg'

    point_data = struct.pack("<ffffff", 1.0, 2.0, 3.0, math.nan, 5.0, 6.0)
    lidar = SimpleNamespace(
        fields=[SimpleNamespace(name=name, offset=offset, datatype=7, count=1)
                for name, offset in (("x", 0), ("y", 4), ("z", 8))],
        is_bigendian=False, height=1, width=2, row_step=24, point_step=12, data=point_data,
    )
    callbacks["/DEPTH_POINTS"](lidar)
    encoded = bytes(nodes.lidar_publisher.messages[-1].data)
    point_step, point_count = struct.unpack_from("<II", encoded)
    assert (point_step, point_count) == (12, 1)
    assert nodes.lidar_publisher.messages[-1].data.typecode == "B"
    assert struct.unpack_from("<fff", encoded, 8) == (1.0, 2.0, -3.0)
    callbacks["/ACCUMULATED_POINTS_MAP"](lidar)
    map_encoded = bytes(nodes.lidar_publishers["lidar_map"].messages[-1].data)
    assert map_encoded == encoded
    assert not nodes.lidar_publishers["lidar_cloud"].messages[-1] is \
        nodes.lidar_publishers["lidar_map"].messages[-1]
    stream_status = nodes.stream_status()
    assert stream_status["imu"]["received"] == stream_status["imu"]["published"] == 1
    assert stream_status["joints"]["received"] == stream_status["joint_state"]["received"] == 1
    assert stream_status["lidar_cloud"]["received"] == stream_status["lidar_cloud"]["published"] == 1
    assert stream_status["lidar_map"]["received"] == stream_status["lidar_map"]["published"] == 1
    assert stream_status["camera_rear"]["received"] == stream_status["camera_rear"]["published"] == 1
    assert not any("image" in topic for topic in nodes.robot.subscriptions)
    assert nodes._source_topics["camera_rear"] == camera_rtsp["camera_rear"]
    assert nodes._source_topics["camera_front"] == camera_rtsp["camera_front"]
    assert nodes.media_workers.rtsp_sources == {}
    assert state_card.dispatch("start", {"_tool_name": "camera_front"})["state"] == "running"
    assert nodes.media_workers.rtsp_sources == {"camera_front": camera_rtsp["camera_front"]}
    assert state_card.dispatch("stop", {"_tool_name": "camera_front"})["state"] == "idle"
    assert nodes.media_workers.rtsp_sources == {}
    assert nodes.front_camera_frame() is None
    assert "/s10/depth" in nodes.robot.subscriptions


def test_camera_streams_and_undistortion_start_on_demand_and_share_front_owner(s10_ros):
    device, ros2 = s10_ros
    camera_rtsp = {
        "camera_front": "rtsp://10.21.33.103:8554/video4",
        "camera_rear": "rtsp://10.21.33.103:8554/video0",
        "camera_left": "rtsp://10.21.33.103:8554/video2",
        "camera_right": "rtsp://10.21.33.103:8554/video6",
    }
    nodes = device.S10Nodes({"camera_rtsp": camera_rtsp, "media_workers": True}, "robot", ros2)
    state_card = device.S10StatePlugin(FakeNative({}), nodes)

    # Bundle startup does not pull RTSP or run undistortion for any camera.
    assert nodes.media_workers.rtsp_sources == {}
    assert not any(nodes.camera_active(lane) for lane in camera_rtsp)

    # Configuring an idle camera updates settings without starting its stream.
    configured = state_card.dispatch("config", {"_tool_name": "camera_rear", "undistort": False})
    assert configured["state"] == "configured"
    assert nodes.media_workers.rtsp_sources == {}

    # Starting camera_front starts only camera_front; other cameras stay idle.
    assert state_card.dispatch("start", {"_tool_name": "camera_front"})["state"] == "running"
    assert set(nodes.media_workers.rtsp_sources) == {"camera_front"}
    assert nodes.media_workers.started_calls == ["camera_front"]

    # Shared consumer (camera_front_depth) reuses the active camera_front stream.
    assert nodes.acquire_camera("camera_front", "camera_front_depth") is True
    assert nodes.media_workers.started_calls == ["camera_front"]

    # Stopping camera_front card keeps the stream alive while depth still owns it.
    nodes._handle_media_result("camera_front", None, b"front-jpeg")
    assert state_card.dispatch("stop", {"_tool_name": "camera_front"})["state"] == "idle"
    assert set(nodes.media_workers.rtsp_sources) == {"camera_front"}
    assert nodes.front_camera_frame() is not None

    # Stopping the last consumer stops the worker and clears the cached frame.
    assert nodes.release_camera("camera_front", "camera_front_depth") is True
    assert nodes.media_workers.rtsp_sources == {}
    assert nodes.media_workers.stopped_calls == ["camera_front"]
    assert nodes.front_camera_frame() is None

    # Clean restart after last consumer stopped works in reverse order too.
    assert nodes.acquire_camera("camera_front", "camera_front_depth") is True
    assert set(nodes.media_workers.rtsp_sources) == {"camera_front"}
    assert state_card.dispatch("start", {"_tool_name": "camera_front"})["state"] == "running"
    assert nodes.release_camera("camera_front", "camera_front_depth") is True
    assert set(nodes.media_workers.rtsp_sources) == {"camera_front"}
    assert state_card.dispatch("stop", {"_tool_name": "camera_front"})["state"] == "idle"
    assert nodes.media_workers.rtsp_sources == {}
    groups = nodes.robot.subscription_groups
    assert "/s10/rear/image/compressed" not in groups
    assert "/s10/left/image" not in groups
    assert groups["/s10/depth"] is not groups["/DEPTH_POINTS"]
    assert nodes._sensor_qos.kwargs == {
        "depth": 1, "history": 1, "reliability": 2, "durability": 2}
    nodes.close()


def test_lidar_packet_uniformly_caps_large_point_cloud(monkeypatch):
    device = _load_device(monkeypatch)
    width = 40000
    data = b"".join(struct.pack("<fff", float(index), 0.0, 0.0) for index in range(width))
    lidar = SimpleNamespace(
        fields=[SimpleNamespace(name=name, offset=offset, datatype=7, count=1)
                for name, offset in (("x", 0), ("y", 4), ("z", 8))],
        is_bigendian=False, height=1, width=width, row_step=width * 12, point_step=12, data=data,
    )

    encoded = device.S10Nodes._pointcloud_packet(lidar)
    point_step, point_count = struct.unpack_from("<II", encoded)

    assert (point_step, point_count) == (12, 10000)
    assert struct.unpack_from("<f", encoded, 8)[0] == 0.0
    assert struct.unpack_from("<f", encoded, 8 + (point_count - 1) * point_step)[0] == 39999.0


def test_lidar_packet_supports_float64_big_endian_and_validates_layout(monkeypatch):
    device = _load_device(monkeypatch)
    point = struct.pack(">ddd", 1.25, -2.5, 3.75)
    fields = [SimpleNamespace(name=name, offset=offset, datatype=8, count=1)
              for name, offset in (("x", 0), ("y", 8), ("z", 16))]
    lidar = SimpleNamespace(fields=fields, is_bigendian=True, height=1, width=1,
                            row_step=24, point_step=24, data=point)
    encoded = device.S10Nodes._pointcloud_packet(lidar)
    assert struct.unpack_from("<II", encoded) == (12, 1)
    assert struct.unpack_from("<fff", encoded, 8) == (1.25, -2.5, -3.75)

    lidar.data = point[:-1]
    assert device.S10Nodes._pointcloud_packet(lidar) is None
    fields[0].datatype = 2
    lidar.data = point
    assert device.S10Nodes._pointcloud_packet(lidar) is None


def test_model_resource_returns_official_urdf(monkeypatch):
    device = _load_device(monkeypatch)
    plugin = device.S10ModelPlugin()
    assert plugin.dispatch("start", {}) == {"state": "ready"}
    assert plugin.dispatch("info", {}) == {"state": "ready"}
    assert plugin.dispatch("stop", {}) == {"state": "idle"}
    result = plugin.dispatch("model", {})
    root = ET.fromstring(result["urdf"])
    assert root.tag == "robot" and root.get("name") == "S10"
    assert all(child.tag in {"link", "joint", "material"} for child in root)
    assert root.find("joint[@name='fl_hipx_joint']") is not None
    assert not root.findall(".//mesh")
    assert len([joint for joint in root.findall("joint") if joint.get("type") != "fixed"]) == 16
    for name in ("front_marker_tip", "front_marker_left", "front_marker_right", "front_marker_close"):
        assert root.find(f"link[@name='{name}']") is not None
    assert root.find("joint[@name='front_marker_tip_joint']") is not None
    marker_origins = [tuple(map(float, root.find(f"joint[@name='front_marker_{name}_joint']/origin").get("xyz").split()))
                      for name in ("tip", "left", "right", "close")]
    assert all(sum(value * value for value in origin) >= 0.005 ** 2 for origin in marker_origins)
    tip_joint = root.find("joint[@name='front_marker_tip_joint']")
    assert tip_joint.find("parent").get("link") == "front_lidar_link"
    assert marker_origins[0][2] > 0.1
    checker = shutil.which("check_urdf")
    if checker:
        urdf_path = DRIVER / "resource" / "S10.urdf"
        subprocess.run([checker, str(urdf_path)], check=True, capture_output=True, text=True)


def test_camera_config_uses_only_four_rtsp_streams():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    assert "camera_topics" not in config
    assert "camera_discovery" not in config
    assert "camera_source" not in config
    assert config["camera_rtsp"] == {
        "camera_front": "rtsp://10.21.33.103:8554/video4",
        "camera_rear": "rtsp://10.21.33.103:8554/video0",
        "camera_left": "rtsp://10.21.33.103:8554/video2",
        "camera_right": "rtsp://10.21.33.103:8554/video6",
    }


def test_rtsp_mjpeg_parser_handles_fragmented_and_multiple_frames():
    from deep_robotics.s10_pro.media_workers import MediaWorkers, _rtsp_command

    class FragmentedStream:
        def __init__(self, data):
            self.data = data

        def read(self, _size):
            chunk, self.data = self.data[:5], self.data[5:]
            return chunk

    frames = []
    worker = MediaWorkers.__new__(MediaWorkers)
    worker._closed = False
    worker._on_result = lambda lane, header, packet: frames.append((lane, header, packet))
    worker._read_mjpeg("camera_front", FragmentedStream(
        b"discard" + b"\xff\xd8frame-one\xff\xd9" + b"\xff\xd8frame-two\xff\xd9"))

    assert frames == [
        ("camera_front", None, b"\xff\xd8frame-one\xff\xd9"),
        ("camera_front", None, b"\xff\xd8frame-two\xff\xd9"),
    ]
    command = _rtsp_command("rtsp://10.21.33.103:8554/video4")
    assert command[0] == "ffmpeg"
    assert command[command.index("-rtsp_transport") + 1] == "tcp"
    assert command[command.index("-i") + 1] == "rtsp://10.21.33.103:8554/video4"
    assert command[command.index("-drop_pkts_on_overflow") + 1] == "1"
    assert command[-1] == "pipe:1"


def test_camera_ros_topics_are_not_subscribed(monkeypatch):
    device = _load_device(monkeypatch)
    sensor_msg = ModuleType("sensor_msgs.msg")
    sensor_msg.PointCloud2 = type("PointCloud2", (), {})
    monkeypatch.setitem(__import__("sys").modules, "sensor_msgs.msg", sensor_msg)
    nodes = device.S10Nodes.__new__(device.S10Nodes)
    nodes.publishers = {}
    subscriptions = []
    nodes.robot = SimpleNamespace(
        get_topic_names_and_types=lambda: [
            ("/camera/front/image_raw", ["sensor_msgs/msg/Image"]),
            ("/usb_camera_3/image_raw", ["sensor_msgs/msg/CompressedImage"]),
        ],
        create_subscription=lambda *args, **kwargs: subscriptions.append((args, kwargs)),
    )
    nodes._media_topic_subscriptions = set()
    nodes._lidar_topics = []
    nodes._lidar_map_topic = "/ACCUMULATED_POINTS_MAP"
    nodes._source_topics = {}
    nodes._sensor_qos = object()
    nodes._lidar_callback_groups = {}
    nodes._media_subscriptions = []
    nodes._media_topic_types = {}
    nodes._media_subscription_handles = {}
    nodes._scan_media_topics()
    assert subscriptions == []


def test_lidar_cloud_probes_previous_pointcloud_topics_but_keeps_map_separate():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    candidates = config["topics"]["lidar_cloud"]
    assert len(candidates) == 22
    assert candidates[0] == "/ALIGNED_POINTS"
    assert "/ACCUMULATED_POINTS_MAP" not in candidates
    assert {"/DEPTH_POINTS", "/local_scans", "/ALIGNED_POINTS",
            "/CLOUD_REGISTERED_BODY", "/FULL_CLOUD_MAP", "/LIDAR/POINTS"} <= set(candidates)


def test_light_cycle_controls_are_scoped_to_breathe_and_blink_actions(monkeypatch):
    device = _load_device(monkeypatch)

    class Native:
        def __init__(self): self.sent = None
        def send(self, *args):
            self.sent = args
            return {"state": "sent"}

    native = Native()
    plugin = device.S10SingleLightPlugin(native, "head")
    schema = plugin.get_tool()["inputSchema"]
    assert schema["x-resource"] == "head_light"
    actions = schema["x-action-params"]
    assert set(actions) == {"constant", "fill_flow", "moving_flow", "gradient_flow", "breathe", "blink"}
    for action in ("constant", "fill_flow", "moving_flow", "gradient_flow"):
        assert "cycle_seconds" not in actions[action]["params"]
    assert set(actions["gradient_flow"]["params"]) == {"color"}
    for action in ("breathe", "blink"):
        assert "cycle_seconds" in actions[action]["params"]
    assert plugin.get_tool()["name"] == "head_light"


def test_media_worker_replaces_stale_queued_frame_without_reporting_failure(monkeypatch):
    device = _load_device(monkeypatch)

    class FullQueue:
        def __init__(self):
            self.items = ["stale"]
        def put_nowait(self, item):
            if self.items:
                import queue
                raise queue.Full
            self.items.append(item)
        def get_nowait(self):
            return self.items.pop(0)

    workers = device.MediaWorkers.__new__(device.MediaWorkers)
    workers._jobs = {"camera_0": FullQueue()}
    workers._closed = False

    assert workers.submit("camera_0", "fresh") is True
    assert workers._jobs["camera_0"].items == ["fresh"]


def test_media_worker_result_queue_replaces_stale_frame(monkeypatch):
    device = _load_device(monkeypatch)

    class FullQueue:
        def __init__(self):
            self.items = [("camera_0", "old", b"old")]
        def put_nowait(self, item):
            if self.items:
                import queue
                raise queue.Full
            self.items.append(item)
        def get_nowait(self):
            return self.items.pop(0)

    results = FullQueue()
    from media_workers import _put_latest
    assert _put_latest(results, ("camera_0", "new", b"new")) is True
    assert results.items == [("camera_0", "new", b"new")]


def test_domain_bridge_replaces_full_lane_with_latest_sample():
    from deep_robotics.s10_pro.domain_bridge import _put_latest

    class FullQueue:
        def __init__(self):
            self.items = ["stale"]
        def put_nowait(self, item):
            if self.items:
                import queue
                raise queue.Full
            self.items.append(item)
        def get_nowait(self):
            return self.items.pop(0)

    messages = FullQueue()
    assert _put_latest(messages, "fresh") is True
    assert messages.items == ["fresh"]


def test_domain_bridge_counts_unreplaceable_full_lane_as_drop_not_error():
    from deep_robotics.s10_pro.domain_bridge import _put_latest

    class RacedQueue:
        def put_nowait(self, _item):
            import queue
            raise queue.Full
        def get_nowait(self):
            import queue
            raise queue.Empty

    assert _put_latest(RacedQueue(), "fresh") is False


def test_media_worker_result_errors_are_throttled_and_reset_after_success(capsys):
    from deep_robotics.s10_pro.media_workers import MediaWorkers

    workers = MediaWorkers.__new__(MediaWorkers)
    workers._result_failures = 0
    workers._on_result = lambda *_args: (_ for _ in ()).throw(RuntimeError("broken"))
    result = ("camera_0", {}, b"frame")

    for _ in range(100):
        workers._handle_result(result)
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 2
    assert "count=1" in lines[0]
    assert "count=100" in lines[1]

    workers._on_result = lambda *_args: None
    workers._handle_result(result)
    workers._on_result = lambda *_args: (_ for _ in ()).throw(RuntimeError("broken"))
    workers._handle_result(result)
    assert "count=1" in capsys.readouterr().out


def test_domain_bridge_publish_error_throttle_boundaries():
    from deep_robotics.s10_pro.domain_bridge import _should_log_failure

    assert [count for count in range(1, 201) if _should_log_failure(count)] == [1, 100, 200]


def test_domain_bridge_log_topic_is_escaped_and_bounded():
    from deep_robotics.s10_pro.domain_bridge import _safe_topic

    assert _safe_topic("/topic\nforged") == "/topic\\nforged"
    escaped = _safe_topic("/" + "x" * 500)
    assert len(escaped) == 120
    assert escaped.endswith("...")


def test_domain_control_subscriber_treats_external_shutdown_as_clean_exit(monkeypatch):
    import queue
    import sys
    from deep_robotics.s10_pro import domain_bridge

    shutdown = {"called": False, "destroyed": False}

    class ExternalShutdownException(Exception):
        pass

    class Node:
        def __init__(self, _name):
            pass

        def create_subscription(self, *_args):
            pass

        def destroy_node(self):
            shutdown["destroyed"] = True

    class Logs:
        @staticmethod
        def install(**_kwargs):
            pass

    common = ModuleType("common")
    common.logsafe = Logs
    rclpy = ModuleType("rclpy")
    rclpy.init = lambda **_kwargs: None
    rclpy.spin = lambda _node: (_ for _ in ()).throw(ExternalShutdownException())
    rclpy.ok = lambda: True
    rclpy.shutdown = lambda: shutdown.update(called=True)
    rclpy_node = ModuleType("rclpy.node")
    rclpy_node.Node = Node
    rclpy_executors = ModuleType("rclpy.executors")
    rclpy_executors.ExternalShutdownException = ExternalShutdownException
    std_msgs = ModuleType("std_msgs")
    std_msgs_msg = ModuleType("std_msgs.msg")
    std_msgs_msg.String = type("String", (), {})
    std_msgs.msg = std_msgs_msg
    for name, module in (("common", common), ("rclpy", rclpy),
                         ("rclpy.node", rclpy_node),
                         ("rclpy.executors", rclpy_executors),
                         ("std_msgs", std_msgs), ("std_msgs.msg", std_msgs_msg)):
        monkeypatch.setitem(sys.modules, name, module)

    ready = []
    pipe = SimpleNamespace(send_bytes=ready.append, close=lambda: None)
    domain_bridge._run_subscriber(queue.Queue(), "/tmp/profile.xml", "/control/velocity", 42, pipe)
    assert ready == [b"ready"]

    assert shutdown == {"called": True, "destroyed": True}


def test_media_worker_uses_independent_result_queue_per_lane():
    import ast

    source = (DRIVER / "media_workers.py").read_text()
    module = ast.parse(source)
    method = next(node for node in module.body if isinstance(node, ast.ClassDef)
                  and node.name == "MediaWorkers")
    add_method = next(node for node in method.body if isinstance(node, ast.FunctionDef)
                      and node.name == "_add")
    source_text = ast.get_source_segment(source, add_method)
    assert "jobs = self._ctx.Queue(maxsize=1)" in source_text
    assert "results = self._ctx.Queue(maxsize=1)" in source_text
    assert "results.get_nowait()" in (DRIVER / "media_workers.py").read_text()
    assert "self._results[lane] = results" in source_text


def test_main_builds_constrained_fastdds_profile_before_runtime(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(DRIVER))
    spec = importlib.util.spec_from_file_location("s10_pro_main_for_test", DRIVER / "main.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    monkeypatch.setattr(module, "resolve_robot_interface", lambda _config: "eth0")

    class FakeSocket:
        def __enter__(self): return self
        def __exit__(self, *_args): pass
        def fileno(self): return 1

    monkeypatch.setattr(module.socket, "socket", lambda *_args: FakeSocket())

    def fake_ioctl(_fd, request_code, _request):
        value = "10.21.33.103" if request_code == 0x8915 else "255.255.255.0"
        return b"\0" * 20 + socket.inet_aton(value)

    monkeypatch.setattr(module.fcntl, "ioctl", fake_ioctl)
    monkeypatch.setenv("S10_FASTDDS_PROFILE", str(tmp_path / "fastdds.xml"))
    monkeypatch.setenv("NETWORK_INTERFACE", "eth0")
    monkeypatch.setenv("ROBOT_NETWORK_CIDR", "10.21.33.0/24")
    profile = module.configure_fastdds_profile({
        "ros": {"robot_interface": "eth0"},
        "basic_server": {"host": "10.21.33.103"},
    })
    root = ET.parse(profile).getroot()
    addresses = [node.text for node in root.findall(".//{*}interfaceWhiteList/{*}address")]
    assert addresses == ["127.0.0.1", "10.21.33.103"]
    assert root.find(".//{*}useBuiltinTransports").text == "false"
    assert root.find(".//{*}sendBufferSize").text == "8388608"
    assert root.find(".//{*}receiveBufferSize").text == "8388608"
    assert module.os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] == str(profile)
    core_profile = ET.parse(module.os.environ["S10_CORE_FASTDDS_PROFILE"]).getroot()
    core_addresses = [node.text for node in core_profile.findall(".//{*}interfaceWhiteList/{*}address")]
    assert core_addresses == ["127.0.0.1"]


def test_main_fails_closed_for_missing_or_mismatched_robot_network(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(DRIVER))
    spec = importlib.util.spec_from_file_location("s10_pro_main_fail_closed_test", DRIVER / "main.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "resolve_robot_interface", lambda _config: "eth0")

    class FakeSocket:
        def __enter__(self): return self
        def __exit__(self, *_args): pass
        def fileno(self): return 1

    monkeypatch.setattr(module.socket, "socket", lambda *_args: FakeSocket())
    monkeypatch.setattr(
        module.fcntl, "ioctl",
        lambda _fd, request_code, _request: b"\0" * 20 + socket.inet_aton(
            "192.168.1.20" if request_code == 0x8915 else "255.255.255.0"))
    monkeypatch.setenv("S10_FASTDDS_PROFILE", str(tmp_path / "must-not-exist.xml"))
    monkeypatch.setenv("NETWORK_INTERFACE", "eth0")
    monkeypatch.setenv("ROBOT_NETWORK_CIDR", "10.21.33.0/24")
    config = {"basic_server": {"host": "10.21.33.103"}}
    with pytest.raises(ValueError, match="not on configured robot subnet"):
        module.configure_fastdds_profile(config)
    assert not (tmp_path / "must-not-exist.xml").exists()

    monkeypatch.setattr(
        module.fcntl, "ioctl",
        lambda _fd, request_code, _request: b"\0" * 20 + socket.inet_aton(
            "10.21.33.2" if request_code == 0x8915 else "255.255.0.0"))
    monkeypatch.setenv("ROBOT_NETWORK_CIDR", "10.21.0.0/16")
    with pytest.raises(ValueError, match="/24 or narrower"):
        module.configure_fastdds_profile(config)

    # A narrow robot CIDR must contain the local interface address too, not
    # merely the robot address and the wider interface subnet.
    monkeypatch.setattr(
        module.fcntl, "ioctl",
        lambda _fd, request_code, _request: b"\0" * 20 + socket.inet_aton(
            "10.21.33.200" if request_code == 0x8915 else "255.255.255.0"))
    monkeypatch.setenv("ROBOT_NETWORK_CIDR", "10.21.33.0/25")
    monkeypatch.setenv("S10_FASTDDS_PROFILE", str(tmp_path / "outside-cidr.xml"))
    with pytest.raises(ValueError, match="address 10.21.33.200 is outside selected robot subnet"):
        module.configure_fastdds_profile(config)
    assert not (tmp_path / "outside-cidr.xml").exists()


def test_main_auto_selects_interface_from_kernel_route(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    spec = importlib.util.spec_from_file_location("s10_pro_main_route_test", DRIVER / "main.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.delenv("NETWORK_INTERFACE", raising=False)
    monkeypatch.setattr(module, "_route_source_ipv4", lambda *_args: ipaddress.ip_address("10.21.33.5"))
    monkeypatch.setattr(module, "_interface_names_for_address", lambda _address: ["eno1"])
    assert module.resolve_robot_interface({"ros": {"robot_interface": "auto"},
                                            "basic_server": {"host": "10.21.33.103"}}) == "eno1"
    monkeypatch.setattr(module, "_interface_names_for_address", lambda _address: ["eno1", "eth0"])
    with pytest.raises(ValueError, match="maps to 2 interfaces"):
        module.resolve_robot_interface({"ros": {"robot_interface": "auto"},
                                        "basic_server": {"host": "10.21.33.103"}})


def test_controlled_spatial_auto_detects_aos_and_external_execution(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(DRIVER))
    from spatial import S10ControlledSpatialPlugin
    monkeypatch.delenv("S10_DRMAP_MODE", raising=False)
    monkeypatch.delenv("S10_DRMAP_PASSWORD", raising=False)

    # drmap accepts POSIX paths even when the test runner uses a drive letter.
    monkeypatch.chdir(tmp_path)
    directory = tmp_path.as_posix()[len(tmp_path.drive):]

    # AOS (103) can host the driver while NOS (106) continues to own drmap.
    monkeypatch.setattr(
        S10ControlledSpatialPlugin,
        "_is_local_address",
        staticmethod(lambda address: str(address) == "10.21.33.103"),
    )
    monkeypatch.setattr("spatial.shutil.which", lambda command: "/usr/bin/drmap" if command == "drmap" else "/usr/bin/ssh")
    plugin = S10ControlledSpatialPlugin({
        "basic_server": {"host": "10.21.33.103"},
        "controlled_spatial": {"mode": "auto", "ssh_host": "10.21.33.106", "directory": directory},
    })
    assert plugin.mode == "ssh"
    assert plugin.dispatch("info", {})["deployment"] == "aos"
    assert plugin.host == "10.21.33.106"

    # A Jetson sees neither robot address locally and uses the same NOS SSH path.
    monkeypatch.setattr(S10ControlledSpatialPlugin, "_is_local_address", staticmethod(lambda _address: False))
    plugin = S10ControlledSpatialPlugin({
        "basic_server": {"host": "10.21.33.103"},
        "controlled_spatial": {"mode": "auto", "ssh_host": "10.21.33.106", "directory": directory},
    })
    assert plugin.mode == "ssh"
    assert plugin.dispatch("info", {})["deployment"] == "external"
    assert plugin.host == "10.21.33.106"
    assert plugin.user == "user"

    # Only a NOS-local deployment may execute drmap without SSH.
    monkeypatch.setattr(S10ControlledSpatialPlugin, "_is_local_address", staticmethod(lambda _address: True))
    plugin = S10ControlledSpatialPlugin({
        "basic_server": {"host": "10.21.33.103"},
        "controlled_spatial": {"mode": "auto", "ssh_host": "10.21.33.106", "directory": directory},
    })
    assert plugin.mode == "local"

    monkeypatch.setattr("spatial.shutil.which", lambda _command: None)
    # Auto mode falls back to SSH when a NOS-local host has no drmap/data mount.
    with pytest.raises(ValueError, match="ssh client is required"):
        S10ControlledSpatialPlugin({
            "basic_server": {"host": "10.21.33.103"},
            "controlled_spatial": {"mode": "auto", "ssh_host": "10.21.33.106", "directory": directory},
        })


def test_service_configures_verified_s10_robot_network_without_shell_exports():
    service_path = DRIVER / "deploy" / "service.yml"
    service = yaml.safe_load(service_path.read_text(encoding="utf-8"))["deep-robotics-s10-pro"]
    environment = dict(item.split("=", 1) for item in service["environment"])
    assert environment["NETWORK_INTERFACE"] == "${S10_NETWORK_INTERFACE:-auto}"
    assert environment["S10_BASIC_SERVER_HOST"] == "${S10_BASIC_SERVER_HOST:-10.21.33.103}"
    assert environment["S10_BASIC_SERVER_TRANSPORT"] == "${S10_BASIC_SERVER_TRANSPORT:-tcp}"
    assert environment["S10_MOTION_ENABLED"] == "${S10_MOTION_ENABLED:-1}"
    assert environment["S10_DRMAP_MODE"] == "${S10_DRMAP_MODE:-auto}"
    assert environment["S10_DRMAP_SSH_HOST"] == "${S10_DRMAP_SSH_HOST:-10.21.33.106}"
    assert environment["S10_DRMAP_SSH_USER"] == "${S10_DRMAP_SSH_USER:-user}"
    assert environment["S10_DRMAP_PASSWORD"] == "${S10_DRMAP_PASSWORD:-'}"
    assert environment["S10_AUDIO_MODE"] == "${S10_AUDIO_MODE:-auto}"
    assert environment["S10_AUDIO_SSH_HOST"] == "${S10_AUDIO_SSH_HOST:-10.21.33.103}"
    assert environment["S10_AUDIO_SSH_PASSWORD"] == "${S10_AUDIO_SSH_PASSWORD:-'}"
    assert environment["S10_SSH_KNOWN_HOSTS"] == (
        "${S10_SSH_KNOWN_HOSTS:-/work/deep_robotics/s10_pro/resource/ssh_known_hosts}")
    assert environment["ROBOT_NETWORK_CIDR"] == "10.21.33.0/24"
    config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    assert config["basic_server"]["host"] == "10.21.33.103"
    assert config["basic_server"]["timeout"] == 2.0
    assert config["controlled_spatial"]["ssh_host"] == "10.21.33.106"
    assert config["controlled_spatial"]["timeout"] == 30
    known_hosts = (DRIVER / "resource" / "ssh_known_hosts").read_text(encoding="utf-8")
    assert known_hosts.startswith("10.21.33.103,10.21.33.106 ssh-ed25519 ")


def test_audio_auto_selects_local_aos_or_ssh_transport(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    import audio

    monkeypatch.delenv("S10_AUDIO_MODE", raising=False)
    monkeypatch.setattr(audio, "_is_local_address", lambda _address: True)
    local = audio._audio_transport({"audio": {"ssh_host": "10.21.33.103"}})
    assert local[0] == "local"
    assert local[4:] == (
        "plughw:CARD=rockchipes8388,DEV=0", "plughw:CARD=rockchipes8388,DEV=0")

    monkeypatch.setattr(audio, "_is_local_address", lambda _address: False)
    monkeypatch.setenv("S10_AUDIO_SSH_PASSWORD", "'")
    monkeypatch.setenv("S10_AUDIO_CAPTURE_DEVICE", "default")
    monkeypatch.setenv("S10_AUDIO_PLAYBACK_DEVICE", "default")
    monkeypatch.setattr(audio.shutil, "which", lambda _program: "/usr/bin/sshpass")
    mode, host, user, password, capture_device, playback_device = audio._audio_transport({"audio": {}})
    assert (mode, host, user, password) == ("ssh", "10.21.33.103", "user", "'")
    assert (capture_device, playback_device) == (
        "plughw:CARD=rockchipes8388,DEV=0", "plughw:CARD=rockchipes8388,DEV=0")
    command, env = audio._audio_launch("arecord", capture_device, mode, host, user, password)
    assert command[:3] == ["sshpass", "-e", "ssh"]
    assert "StrictHostKeyChecking=yes" in command
    assert "GlobalKnownHostsFile=/dev/null" in command
    assert command[-2] == "user@10.21.33.103"
    assert "arecord" in command[-1]
    assert env["SSHPASS"] == "'"
    playback, _ = audio._audio_launch("aplay", playback_device,
                                      mode, host, user, password)
    assert "plughw:CARD=rockchipes8388,DEV=0" in playback[-1]


def test_core_domain_bridge_is_spawned_and_uses_bounded_latest_value_lanes():
    source = (DRIVER / "domain_bridge.py").read_text(encoding="utf-8")
    assert 'mp.get_context("spawn")' in source
    assert "Queue(maxsize=1)" in source
    assert "logsafe.install(check_fd=False)" in source
    assert 'os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile' in source
    assert 'os.environ["ROS_DOMAIN_ID"] = str(domain)' in source
    assert "interfaceWhiteList" not in source


def test_vendor_runtime_can_skip_core_context_for_process_isolated_bridge(monkeypatch):
    from common import vendor_runtime

    calls = []

    class Context:
        pass

    class Executor:
        def __init__(self, context):
            self.context = context
        def shutdown(self):
            pass

    class FakeRclpy:
        class executors:
            MultiThreadedExecutor = Executor
        @staticmethod
        def init(*, context, domain_id):
            calls.append((context, domain_id))
        @staticmethod
        def ok(*, context):
            return True
        @staticmethod
        def shutdown(*, context):
            calls.append(("shutdown", context))

    monkeypatch.setitem(__import__("sys").modules, "rclpy", FakeRclpy)
    monkeypatch.setitem(__import__("sys").modules, "rclpy.executors", FakeRclpy.executors)
    monkeypatch.setitem(__import__("sys").modules, "rclpy.context",
                        SimpleNamespace(Context=Context))
    ros = vendor_runtime.DualDomainROS2(0, None)
    assert len([call for call in calls if isinstance(call, tuple) and len(call) == 2
                and call[1] == 0]) == 1
    assert ros.ctx_core is None and ros.executor_core is None
    ros.shutdown()


def test_skeleton_maps_all_s10_motor_fields_and_urdf_order(monkeypatch):
    device = _load_device(monkeypatch)
    raw = [{"q": idx / 10, "dq": 1, "tau": 2, "temperature": [30]} for idx in range(16)]
    result = device._skeleton_payload({"MotorStatus": {"Joint": raw}, "MotionStatus": {"Roll": 0, "Pitch": 0, "Yaw": 0}})
    assert result["format"] == "sensor/skeleton"
    assert result["joint_count"] == 16
    assert [joint["name"] for joint in result["joints"]] == list(device.JOINT_NAMES)
    assert result["joints"][-1]["q"] == pytest.approx(
        -1.5 + math.radians(device.JOINT_OFFSETS_DEG[-1]) - device.MODEL_REFERENCE_ANGLES[-1])
    assert result["joints"][0]["temperature"] == [30]
    assert result["imu_quat"] == [1, 0, 0, 0]


def test_joints_are_reordered_by_data_id_and_name(monkeypatch):
    device = _load_device(monkeypatch)
    raw = [
        {"name": [70, 82, 72, 88], "data_id": 4, "position": 4.0},
        {"name": "FLHX", "data_id": 0, "position": 1.0},
    ]
    ordered = device._order_joints(raw)
    assert ordered[0]["position"] == 1.0
    assert ordered[4]["position"] == 4.0
    assert ordered[1] is None


def test_joints_ascii_motor_indices_follow_urdf_order(monkeypatch):
    device = _load_device(monkeypatch)
    raw = [{"name": list(str(index).encode("ascii")), "data_id": 14000 + index,
            "position": float(index)} for index in reversed(range(16))]
    ordered = device._order_joints(raw)
    assert [joint["position"] for joint in ordered] == list(map(float, range(16)))


def test_skeleton_applies_vendor_direction_offset_and_reference_pose(monkeypatch):
    device = _load_device(monkeypatch)
    raw = [{"name": list(str(index).encode("ascii")), "position": 0.0}
           for index in range(16)]
    skeleton = device._skeleton_payload({}, raw_joints=raw)
    for index, joint in enumerate(skeleton["joints"]):
        expected = (math.radians(device.JOINT_OFFSETS_DEG[index])
                    - device.MODEL_REFERENCE_ANGLES[index])
        assert joint["q"] == pytest.approx(expected)


def test_navigation_actions_use_s10_pro_native_commands(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({"navigation_task_timeout": 45})
    plugin = device.S10NavigationPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))

    result = plugin.dispatch("goal", {"x": 1.2, "y": -0.4, "yaw_degrees": math.degrees(0.5), "confirm": True})
    assert result["state"] == "accepted"
    assert result["action_id"].startswith("s10_navigation_")
    plugin.response_sent(result["action_id"])
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and not terminals:
        time.sleep(0.01)
    assert terminals == [(result["action_id"], "completed", {
        "state": "completed",
        "response": {"PatrolDevice": {"Items": {"NavigationState": "completed"}}},
        "command_response": {"state": "sent"},
    })]
    args, kwargs = next((args, kwargs) for args, kwargs in native.calls
                        if args[:2] == (0x00100003, 0x00100002))
    assert args[:2] == (0x00100003, 0x00100002)
    assert args[2]["Item"][0]["PosX"] == 1.2
    assert args[2]["Item"][0]["AngleYaw"] == pytest.approx(0.5)
    assert kwargs["response_timeout"] == 45

    plugin.dispatch("localize", {"x": 1, "y": 2, "yaw_degrees": 90, "confirm": True})
    assert native.calls[-1][0][2]["Yaw"] == pytest.approx(math.pi / 2)

    plugin.dispatch("cancel", {})
    assert native.calls[-1][0][:2] == (0x00100003, 0x00100004)


def test_navigation_pose_reports_angles_in_degrees(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    native.request = lambda *_args, **_kwargs: {"PatrolDevice": {"Items": {
        "Roll": 0.0, "Pitch": math.pi / 4, "Yaw": -math.pi / 2, "PosX": 1,
    }}}

    result = device.S10NavigationPlugin(native).dispatch("pose", {})["PatrolDevice"]["Items"]

    assert result == {"PosX": 1, "RollDegrees": 0.0, "PitchDegrees": 45.0, "YawDegrees": -90.0}


def test_navigation_declares_completion_and_rejects_unconfirmed_goals(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({"navigation_task_timeout": 45})
    plugin = device.S10NavigationPlugin(native)
    schema = plugin.get_tool()["inputSchema"]
    assert schema["x-is-dangerous"] is True
    assert schema["x-completion"] == {"actions": ["goal", "route"], "timeout": 55}
    assert schema["x-resource"] == ["base", "map"]
    assert "confirm" in schema["x-action-params"]["goal"]["params"]
    assert "confirm" in schema["x-action-params"]["route"]["params"]
    assert plugin.dispatch("goal", {"x": 1, "y": 2, "yaw_degrees": 0})["code"] == "INVALID_ARGUMENT"
    assert native.calls == []


def test_navigation_pauses_an_active_servo_before_starting_goal(monkeypatch):
    device = _load_device(monkeypatch)
    plugin = device.S10NavigationPlugin(FakeNative({"navigation_task_timeout": 1}))
    paused = []
    plugin.attach_servo(SimpleNamespace(chassis_lifecycle=threading.RLock(), pause_for_explicit_command=paused.append))
    plugin._acp_callback = lambda *_args: None

    result = plugin.dispatch("goal", {"x": 1, "y": 2, "yaw_degrees": 0, "confirm": True})
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and plugin.is_moving():
        time.sleep(0.01)

    assert result["state"] == "accepted"
    assert paused == ["goal"]
    assert not plugin.is_moving()


def test_navigation_route_uses_native_multi_item_contract(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({"navigation_task_timeout": 2})
    plugin = device.S10NavigationPlugin(native)
    accepted = plugin.dispatch("route", {"confirm": True, "gait": "navigation_flat",
        "waypoints": [{"x": 1, "y": 2, "yaw_degrees": 90},
                      {"x": 3, "y": 4, "yaw_degrees": -45, "point_type": 0}]})
    assert accepted["state"] == "accepted" and accepted["waypoint_count"] == 2
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and plugin._active_goal is not None:
        time.sleep(0.01)
    request = next(args for args, _kwargs in native.calls if args[:2] == (0x00100003, 0x00100002))
    items = request[2]["Item"]
    assert [item["Value"] for item in items] == [0, 1]
    assert [item["PointInfo"] for item in items] == [1, 0]
    assert [item["AngleYaw"] for item in items] == pytest.approx([math.pi / 2, -math.pi / 4])
    invalid = plugin.dispatch("route", {"confirm": True, "waypoints": []})
    assert invalid["code"] == "INVALID_ARGUMENT"


def test_navigation_cancel_reports_one_terminal_callback(monkeypatch):
    device = _load_device(monkeypatch)
    started = threading.Event()
    release = threading.Event()

    class BlockingNative(FakeNative):
        def request(self, message_type, command, *args, **kwargs):
            self.calls.append(((message_type, command, *args), kwargs))
            if command == 0x00100002:
                started.set()
                assert release.wait(1)
                return {"state": "finished"}
            return {"ErrorCode": 0x2302}

    native = BlockingNative({"navigation_task_timeout": 2})
    plugin = device.S10NavigationPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    accepted = plugin.dispatch("goal", {"x": 1, "y": 2, "yaw_degrees": 0, "confirm": True})
    assert started.wait(1)
    conflict = plugin.dispatch("goal", {"x": 3, "y": 4, "yaw_degrees": 0, "confirm": True})
    assert conflict["code"] == "ACTION_IN_PROGRESS"
    from common.vendor_runtime import marked_strings
    assert not marked_strings(conflict)
    assert plugin.dispatch("cancel", {})["status"] == "cancelled"
    assert terminals == []
    plugin.response_sent(accepted["action_id"])
    plugin.response_sent(accepted["action_id"])
    release.set()
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and not terminals:
        time.sleep(0.01)
    assert terminals == [(accepted["action_id"], "cancelled", {
        "state": "cancelled", "reason": "navigation_cancelled",
    })]


def test_navigation_request_timeout_reports_acp_error(monkeypatch):
    device = _load_device(monkeypatch)

    class FailingNative(FakeNative):
        def request(self, *args, **kwargs):
            self.calls.append((args, kwargs))
            if args[1] == 0x00100004:
                return {"ErrorCode": 0}
            raise TimeoutError("navigation task timed out")

    plugin = device.S10NavigationPlugin(FailingNative({"navigation_task_timeout": 1}))
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    accepted = plugin.dispatch("goal", {"x": 1, "y": 2, "yaw_degrees": 0, "confirm": True})
    plugin.response_sent(accepted["action_id"])
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and not terminals:
        time.sleep(0.01)
    assert terminals == [(accepted["action_id"], "error", {
        "state": "error", "message": "navigation task timed out",
    })]
    assert plugin.native.calls[-1][0][1] == 0x00100004


def test_navigation_stale_worker_cannot_cancel_new_goal(monkeypatch):
    device = _load_device(monkeypatch)
    nav = device.S10NavigationPlugin(FakeNative({}))
    nav._active_goal = "new"
    nav._abort_goal("old", "late timeout")
    assert nav._active_goal == "new" and not nav.native.calls


def test_navigation_failed_cancel_is_not_success(monkeypatch):
    device = _load_device(monkeypatch)
    nav = device.S10NavigationPlugin(FakeNative({}))
    nav._active_goal = pending = device._NavigationActionId(nav)
    nav.response_sent(pending)
    nav.native.request = lambda *args: {"PatrolDevice": {"Items": {"ErrorCode": 0xA402}}}
    events = []
    nav._acp_callback = lambda *args: events.append(args)
    assert nav.stop()["reason"] == "navigation_cancel_failed"
    assert len(events) == 1 and events[0][:2] == (pending, "error")


def test_navigation_cancel_timeout_releases_action_and_reports_error(monkeypatch):
    device = _load_device(monkeypatch)
    started = threading.Event()

    class CancelFailNative(FakeNative):
        def request(self, *args, **kwargs):
            self.calls.append((args, kwargs))
            if len(args) > 1 and args[1] == 0x00100002:
                started.set()
                return {"state": "accepted"}
            if len(args) > 1 and args[1] == 0x00100004:
                raise TimeoutError("cancel timed out")
            return {"PatrolDevice": {"Items": {"NavigationState": "running"}}}

    native = CancelFailNative({"navigation_task_timeout": 5})
    plugin = device.S10NavigationPlugin(native)
    terminals = []
    plugin._acp_callback = lambda *event: terminals.append(event)
    accepted = plugin.dispatch("goal", {"x": 1, "y": 2, "yaw_degrees": 0, "confirm": True})
    assert started.wait(1)
    plugin.response_sent(accepted["action_id"])
    result = plugin.dispatch("cancel", {})
    assert result["state"] == "error"
    assert terminals == [(accepted["action_id"], "error", {
        "state": "error", "reason": "navigation_cancel_failed", "message": "cancel timed out",
    })]
    assert plugin.dispatch("goal", {"x": 3, "y": 4, "yaw_degrees": 0, "confirm": True})["state"] == "accepted"


def test_loco_card_uses_shared_action_names_and_native_velocity_commands(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10MotionPlugin(native)
    plugin._acp_callback = lambda *_args: None
    definition = plugin.get_tool()
    assert set(definition["inputSchema"]["x-completion"]["actions"]) == {
        "move", "manual_control", "stand_up", "stand_down", "damp", "gait",
    }
    assert "enter_rl_control" not in definition["inputSchema"]["x-action-params"]
    assert definition["inputSchema"]["x-completion"]["timeout"] > 60
    assert "confirm" in definition["inputSchema"]["properties"]
    for action in ("damp", "gait", "mode"):
        assert "confirm" in definition["inputSchema"]["x-action-params"][action]["params"]
    for action in ("move", "manual_control", "stand_up", "stand_down", "stop_move"):
        assert "confirm" not in definition["inputSchema"]["x-action-params"][action]["params"]
    assert definition["inputSchema"]["x-is-dangerous"] is True
    assert definition["inputSchema"]["x-resource"] == "base"
    assert "x-completion" not in definition
    assert definition["name"] == "loco"
    assert {"move", "stop_move", "stand_up", "stand_down", "damp"} <= set(definition["inputSchema"]["x-action-params"])
    try:
        result = plugin.dispatch("move", {"vx": 0.5, "vy": 0.1, "yaw_rate_deg_s": math.degrees(0.2), "duration": 1})
        assert result["state"] == "streaming"
        assert result["action_id"].startswith("s10_move_")
        assert native.calls[-1][0][1] == 0x00110002
        assert native.calls[-1][0][2] == pytest.approx({"X": 0.5, "Y": 0.1, "Z": 0.0,
                                                         "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.2})
        assert native.calls[-3][0][1:] == (0x00500002, {"Mode": 1})
        assert native.calls[-2][0][1:] == (0x00300002, {"GaitParam": 0x3002})
        result = plugin.dispatch("stop_move", {})
        assert result["state"] == "stopped"
        assert native.calls[-2][0][1] == 0x00100002
        assert native.calls[-1][0][1] == 0x00110002
    finally:
        plugin.stop()


def test_loco_stand_actions_return_action_ids_and_complete_from_state_reports(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10MotionPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    native.reports.clear()
    native.reports["basic"] = {"PatrolDevice": {"Items": {"BasicStatus": {"MotionState": 1}}}}
    stand_up = plugin.dispatch("stand_up", {})
    assert stand_up["state"] == "accepted"
    assert stand_up["action_id"].startswith("s10_stand_up_")
    time.sleep(0.05)
    assert terminals == []
    native.reports["basic"] = {"PatrolDevice": {"Items": {"BasicStatus": {"MotionState": 17}}}}
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and not terminals:
        time.sleep(0.01)
    assert terminals == [(stand_up["action_id"], "completed", {
        "state": "completed", "action": "stand_up", "observed": {"MotionState": 17},
    })]

    native.reports["basic"] = {"PatrolDevice": {"Items": {"BasicStatus": {"MotionState": 17}}}}
    stand_down = plugin.dispatch("stand_down", {})
    time.sleep(0.05)
    assert len(terminals) == 1
    native.reports["basic"] = {"PatrolDevice": {"Items": {"BasicStatus": {"MotionState": 4}}}}
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and len(terminals) < 2:
        time.sleep(0.01)
    assert stand_down["action_id"].startswith("s10_stand_down_")
    assert terminals[-1] == (stand_down["action_id"], "completed", {
        "state": "completed", "action": "stand_down", "observed": {"MotionState": 4},
    })
    assert [call[0][1:] for call in native.calls] == [
        (0x00200002, {"MotionParam": 1}),
        (0x00200002, {"MotionParam": 4}),
    ]
    assert all(call[1] == {} for call in native.calls)
    plugin.stop()


def test_loco_timed_move_expires_with_zero_velocity(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10MotionPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    plugin.start()
    try:
        accepted = plugin.dispatch("move", {"vx": 0.2, "duration": 0.02})
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            if len(native.calls) >= 2 and native.calls[-1][0][2]["X"] == 0:
                break
            time.sleep(0.01)
        assert len(native.calls) >= 2
        assert native.calls[-1][0][1] == 0x00110002
        assert native.calls[-1][0][2] == {
            "X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0,
        }
        assert terminals == [(accepted["action_id"], "completed", {
            "state": "completed", "reason": "duration_elapsed",
        })]
    finally:
        plugin.stop()


def test_loco_stop_start_recreates_stream_worker(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10MotionPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    plugin.start()
    plugin.stop()
    plugin.start()
    try:
        accepted = plugin.dispatch("move", {"vx": 0.2, "duration": 0.02})
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline and not terminals:
            time.sleep(0.01)
        assert any(len(call[0]) > 2 and isinstance(call[0][2], dict)
                   and call[0][2].get("X") == 0.0 for call in native.calls)
        assert terminals == [(accepted["action_id"], "completed", {
            "state": "completed", "reason": "duration_elapsed",
        })]
    finally:
        plugin.stop()


def test_loco_explicit_stop_cancels_move_and_sends_zero(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10MotionPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    try:
        accepted = plugin.dispatch("move", {"vx": 0.2, "duration": -1})
        assert accepted["duration"] == 60
        assert plugin.dispatch("stop_move", {})["state"] == "stopped"
        assert terminals == [(accepted["action_id"], "cancelled", {
            "state": "cancelled", "reason": "stopped_or_replaced",
        })]
        assert native.calls[-1][0][2] == {
            "X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0,
        }
    finally:
        plugin.stop()


def test_axis_stream_has_action_id_and_acp_cancel(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10MotionPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    try:
        accepted = plugin.dispatch("manual_control", {"x": 0.2, "duration": 60})
        assert accepted["action_id"].startswith("s10_manual_control_")
        assert plugin.dispatch("stop_move", {})["state"] == "stopped"
        assert terminals == [(accepted["action_id"], "cancelled", {
            "state": "cancelled", "reason": "stopped_or_replaced",
        })]
    finally:
        plugin.stop()


def test_zero_duration_stream_is_synchronous_and_does_not_register_acp(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10MotionPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    result = plugin.dispatch("move", {"vx": 0, "duration": 0})
    assert result["state"] == "stopped"
    assert "action_id" not in result
    assert terminals == []


def test_loco_stream_send_error_reports_terminal_error(monkeypatch):
    device = _load_device(monkeypatch)

    class FailingNative(FakeNative):
        def send(self, *args, **kwargs):
            self.calls.append((args, kwargs))
            if len(self.calls) == 4:
                raise OSError("socket closed")
            return {"state": "sent"}

    native = FailingNative({})
    plugin = device.S10MotionPlugin(native)
    terminals = []
    plugin._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    plugin.start()
    try:
        accepted = plugin.dispatch("move", {"vx": 0.2, "duration": 1})
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline and not terminals:
            time.sleep(0.01)
        assert terminals[0][0:2] == (accepted["action_id"], "error")
        assert "socket closed" in terminals[0][2]["message"]
        assert native.calls[-1][0][2]["X"] == 0.0
    finally:
        plugin.stop()


def test_actuator_lifecycle_never_starts_charging_or_sends_idle_commands(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({"navigation_task_timeout": 45})
    plugins = [
        device.S10MotionPlugin(native),
        device.S10ChargePlugin(native),
        device.S10NavigationPlugin(native),
    ]

    for plugin in plugins:
        assert plugin.dispatch("start", {}) == {"state": "ready"}
        assert plugin.dispatch("stop", {}) == {"state": "idle"}
        assert plugin.dispatch("info", {}) == {"state": "ready"}
    assert native.calls == []

    charging = plugins[1]
    charging.dispatch("start_charging", {"confirm": True})
    assert native.calls[-1][0] == (0x00100004, 0x00100002, {"Charge": 1})
    charging.dispatch("stop_charging", {"confirm": True})
    assert native.calls[-1][0] == (0x00100004, 0x00100002, {"Charge": 0})


def test_controlled_spatial_uses_fixed_drmap_commands_and_confirmation(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    from spatial import S10ControlledSpatialPlugin

    calls = []

    inventory = {"maps": []}

    def run(argv, **kwargs):
        calls.append((argv, kwargs))
        if "drmap map disk" in argv[-1]:
            return SimpleNamespace(returncode=0, stdout="42 GB free", stderr="")
        if "drmap map activate office" in argv[-1]:
            inventory.update(active_map="office", maps=[{"name": "office", "is_active": True, "is_valid": True}])
        if "drmap mapping stop" in argv[-1]:
            activate = "--no-activate" not in calls[-2][0][-1]
            name = f"office-{len(calls)}"
            if activate:
                inventory["active_map"] = name
                for item in inventory["maps"]:
                    item["is_active"] = False
            inventory["maps"].append({"name": name, "is_valid": True, "is_active": activate})
        return SimpleNamespace(returncode=0, stdout=json.dumps(inventory), stderr="")

    monkeypatch.setattr(subprocess, "run", run)
    plugin = S10ControlledSpatialPlugin({"basic_server": {"host": "10.21.33.103"},
                                         "controlled_spatial": {"mode": "ssh", "ssh_host": "10.21.33.106"}})
    assert plugin.get_tool()["inputSchema"]["x-resource"] == "map"
    assert plugin.dispatch("start", {}) == {"state": "ready", "active_map": None}
    assert "drmap --format json map list" in calls.pop()[0][-1]
    assert plugin.dispatch("stop", {}) == {"state": "idle"}
    assert plugin.dispatch("unknown", {}) is None
    started = plugin.dispatch("mapping_start", {"map_name": "survey"})
    assert started["status"] == "mapping"
    assert "drmap mapping start survey" in calls[-1][0][-1]
    stopped = plugin.dispatch("mapping_stop", {})
    assert stopped["status"] == "stopped"
    assert "drmap mapping stop" in calls[-2][0][-1]
    before_list = len(calls)
    listed = plugin.dispatch("map_list", {})
    assert len(listed["data"]["maps"]) == 1
    assert listed["data"]["maps"][0]["is_valid"] is True
    assert listed["map_disk"] == "42 GB free"
    (command, _), (disk_command, _) = calls[before_list:]
    assert command[:3] == ["ssh", "-o", "BatchMode=yes"]
    assert "StrictHostKeyChecking=yes" in command
    assert any(value.startswith("UserKnownHostsFile=") for value in command)
    assert "GlobalKnownHostsFile=/dev/null" in command
    assert "user@10.21.33.106" in command
    assert "drmap --format json map list" in command[-1]
    assert disk_command[:-1] == command[:-1]
    assert "drmap map disk" in disk_command[-1]
    assert plugin.dispatch("map_disk", {})["ok"] is True
    assert "drmap map disk" in calls[-1][0][-1]
    assert plugin.dispatch("mapping_status", {})["ok"] is True
    assert "drmap mapping status" in calls[-2][0][-1]
    assert "systemctl is-active mapping.service" in calls[-1][0][-1]
    assert "systemctl is-active localization.service" in calls[-1][0][-1]
    assert "cat /tmp/mapping_path.env" in calls[-1][0][-1]
    assert plugin.dispatch("map_activate", {"map_name": "office"})["code"] == "INVALID_ARGUMENT"
    assert plugin.dispatch("map_activate", {"confirm": True, "map_name": "office"})["ok"] is True
    assert "drmap map activate office" in calls[-2][0][-1]
    assert plugin.select_map("office")["ok"] is True
    assert "drmap map apply office && systemctl restart localization.service" in calls[-2][0][-1]
    assert plugin.dispatch("mapping_start", {"confirm": True})["ok"] is True
    assert "drmap mapping start" in calls[-1][0][-1]
    assert plugin.dispatch("mapping_stop", {"confirm": True})["ok"] is True
    assert plugin.dispatch("mapping_start", {
        "confirm": True, "map_name": "office north", "no_activate": True, "no_rviz": True,
    })["ok"] is True
    assert "drmap mapping start 'office north' --no-activate --no-rviz" in calls[-1][0][-1]
    assert plugin.dispatch("mapping_stop", {"confirm": True})["ok"] is True
    assert "drmap mapping stop" in calls[-2][0][-1]
    assert plugin.dispatch("mapping_start", {
        "confirm": True, "map_name": "bad\nname",
    })["code"] == "INVALID_ARGUMENT"


def test_controlled_spatial_reports_invalid_json_and_remote_failures(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    from spatial import S10ControlledSpatialPlugin

    responses = [SimpleNamespace(returncode=0, stdout="not-json", stderr=""),
                 SimpleNamespace(returncode=2, stdout="", stderr="permission denied")]
    monkeypatch.setattr(subprocess, "run", lambda *args, **kwargs: responses.pop(0))
    plugin = S10ControlledSpatialPlugin({"basic_server": {"host": "10.21.33.103"},
                                         "controlled_spatial": {"mode": "ssh"}})
    assert plugin.dispatch("map_list", {})["code"] == "INVALID_JSON_OUTPUT"
    assert plugin.dispatch("mapping_start", {"confirm": True})["code"] == "MAP_UNAVAILABLE"


def test_controlled_spatial_tags_match_g1_contract_and_persist_by_map(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(DRIVER))
    from spatial import S10ControlledSpatialPlugin

    class Navigation:
        def is_moving(self):
            return False

        def dispatch(self, action, args):
            if action == "pose":
                return {"PatrolDevice": {"Items": {"Location": 0, "Relocation": 1, "PosX": 1.25, "PosY": -0.5,
                                                     "PosZ": 0, "YawDegrees": 90}}}
            return {"state": "accepted", "action": action, "args": args}

    monkeypatch.setattr(subprocess, "run", lambda *args, **kwargs:
                        SimpleNamespace(returncode=0, stdout="", stderr=""))
    tags_file = tmp_path / "tags.json"
    plugin = S10ControlledSpatialPlugin({"basic_server": {"host": "10.21.33.103"},
        "controlled_spatial": {"mode": "ssh", "tags_file": str(tags_file)}}, Navigation())
    monkeypatch.setattr(plugin, "_map_inventory", lambda: {
        "active_map": "office", "maps": [{"name": "office", "is_valid": True, "is_active": True}]})
    tagged = plugin.dispatch("tag_place", {"name": "dock", "description": "charging bay"})
    assert tagged["ok"] is True
    assert tagged["tag"]["x"] == 1.25
    listed = plugin.dispatch("list_tags", {})
    assert listed["map"] == "office" and listed["tags"][0]["name"] == "dock"
    nav = plugin.dispatch("navigate_to_tag", {"tag_name": "dock", "speed": 0.5,
                                                "mode": 0, "confirm": True})
    assert nav["args"]["x"] == 1.25
    assert nav["args"]["yaw_degrees"] == 90
    assert nav["args"]["avoid_obstacles"] is True
    assert nav["args"]["autonomous"] is True
    assert nav["status"] == "navigating" and nav["target"] == "dock"
    assert nav["pose"]["yaw"] == pytest.approx(math.pi / 2)
    assert tags_file.exists()


@pytest.fixture
def spatial_card(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(DRIVER))
    from spatial import S10ControlledSpatialPlugin

    tags_file = tmp_path / "tags.json"
    monkeypatch.setenv("S10_DRMAP_TAGS_FILE", str(tags_file))
    monkeypatch.setenv("S10_DRMAP_MODE", "ssh")
    monkeypatch.setattr(S10ControlledSpatialPlugin, "_is_local_address", staticmethod(lambda _: False))
    monkeypatch.setattr("spatial.shutil.which", lambda _: "/usr/bin/ssh")
    inventory = {"active_map": "office", "maps": [{"name": "office", "is_valid": True, "is_active": True}]}

    def run(self, command, **kwargs):
        if "drmap mapping stop" in command:
            inventory["maps"].append({"name": "survey-1234", "is_valid": True})
        if "drmap map activate survey-1234" in command:
            inventory["active_map"] = "survey-1234"
            for item in inventory["maps"]:
                item["is_active"] = item["name"] == inventory["active_map"]
        return {"ok": True, "data": inventory}

    monkeypatch.setattr(S10ControlledSpatialPlugin, "_run_command", run)

    class Navigation:
        def __init__(self):
            self.pose = {"Location": 0, "Relocation": 1, "PosX": 1, "PosY": 2, "YawDegrees": 90}
            self.goals = []

        def is_moving(self):
            return False

        def stop(self):
            self.stopped = True

        def dispatch(self, action, args):
            if action == "pose":
                return {"PatrolDevice": {"Items": self.pose}}
            assert action == "goal"
            self.goals.append(args)
            return {"state": "accepted", "action_id": "fake-goal", "args": args}

    return lambda: S10ControlledSpatialPlugin({}, Navigation())


def test_controlled_spatial_tianyi_menu_and_legacy_aliases(spatial_card):
    card = spatial_card()
    schema = card.get_tool()["inputSchema"]
    actions = schema["properties"]["action"]["enum"]
    assert actions[:12] == [
        "start_mapping", "stop_mapping", "tag_place", "untag_place", "list_tags",
        "list_maps", "delete_map", "navigate_to_tag", "navigate_to_pose",
        "stop_nav", "get_pose", "get_localization_quality",
    ]
    assert not set(actions).intersection({"mapping_start", "mapping_stop", "map_list",
                                          "map_apply", "map_delete", "cancel", "pose"})
    assert set(actions) == set(schema["x-action-params"])
    params = {p for item in schema["x-action-params"].values() for p in item["params"]}
    # Legacy native goal/localize fields remain declared outside the canvas menu.
    assert params == set(schema["properties"]) - {"action", "z", "yaw_degrees", "point_type"}
    assert {"z", "yaw_degrees", "point_type"} <= set(schema["properties"])
    action_params = schema["x-action-params"]
    assert action_params["start_mapping"]["params"] == ["map_name"]
    assert action_params["stop_mapping"]["params"] == []
    assert action_params["tag_place"]["params"] == ["name", "description"]
    assert not {"no_activate", "no_rviz", "overwrite"}.intersection(schema["properties"])
    assert action_params["stop_nav"]["params"] == []
    assert "confirm" not in action_params["start_mapping"]["params"]
    assert "confirm" not in action_params["stop_mapping"]["params"]
    for legacy, canonical in card.LEGACY_ACTIONS.items():
        if canonical in card.CONFIRM_ACTIONS:
            for action in (legacy, canonical):
                assert card.dispatch(action, {"confirm": False})["code"] == "INVALID_ARGUMENT"
    listed = card.dispatch("list_maps", {})
    assert listed["active_map"] == "office"
    assert listed["maps"] == card.dispatch("map_list", {})["data"]["maps"]
    assert card.select_map("office")["status"] == "loaded"
    start = card.dispatch("start_mapping", {"map_name": "survey", "no_activate": True})
    assert start["status"] == "mapping"
    assert card.dispatch("get_pose", {})["code"] == "MAPPING_ACTIVE"
    stop = card.dispatch("stop_mapping", {})
    assert stop["status"] == "stopped" and stop["map_name"] == "survey-1234"
    assert stop["saved"] is True and stop["activated"] is False


def test_spatial_map_summary_precedes_details(spatial_card, monkeypatch):
    card = spatial_card()
    inventory = {"active_map": "old", "maps": [{"name": "old", "is_valid": True, "is_active": True}]}
    monkeypatch.setattr(card, "_run_drmap", lambda *args: {"ok": True, "data": inventory, "stdout": "x" * 5000})
    assert card.dispatch("start_mapping", {})["ok"]
    inventory["maps"][0]["is_active"] = False
    inventory["active_map"] = "survey-1234"
    inventory["maps"].append({"name": "survey-1234", "is_valid": True, "is_active": True})
    stop = card.dispatch("stop_mapping", {})
    assert stop["ok"] and stop["saved"] and stop["activated"] and "stdout" not in stop
    listed = card.dispatch("list_maps", {})
    assert listed["map_count"] == 2 and "stdout" not in listed
    assert listed["map_summary"] == [{"name": "survey-1234", "status": "当前使用"},
                                     {"name": "old", "status": "已保存"}]
    assert list(listed).index("map_summary") < list(listed).index("maps")


def test_spatial_tag_preview(spatial_card):
    card = spatial_card()
    assert card.dispatch("list_tags", {})["tag_names"] == []
    for name in ("B", "A"):
        assert card.dispatch("tag_place", {"name": name, "description": "x" * 80})["ok"]
    result = card.dispatch("list_tags", {})
    assert list(result)[:3] == ["ok", "tag_count", "tag_names"]
    assert result["tag_count"] == 2 and result["tag_names"] == ["A", "B"]
    assert [entry["name"] for entry in result["tag_summary"]] == ["A", "B"]
    assert all(set(entry) == {"name", "distance", "bearing"} for entry in result["tag_summary"])
    assert result["tags"][1]["x"] == 1
    card.navigation.pose = {}
    assert card.dispatch("list_tags", {})["tag_summary"] == [{"name": "A"}, {"name": "B"}]


def test_controlled_spatial_pose_and_relative_tags(spatial_card):
    card = spatial_card()
    raw = card.navigation.pose
    raw.update(Confidence=0.98)
    assert card.dispatch("pose", {})["PatrolDevice"]["Items"] == raw
    pose = card.dispatch("get_pose", {})
    assert pose["pose"] == {"x": 1, "y": 2, "yaw": math.pi / 2}
    assert pose["map"] == "office" and pose["map_status"] == "localized"
    assert card.dispatch("get_localization_quality", {})["quality"] == 98
    tag = card.dispatch("tag_place", {"name": "dock"})
    assert tag["status"] == "tagged" and tag["name"] == "dock" and tag["pose"] == pose["pose"]
    raw.update(PosX=0)
    entry, = card.dispatch("list_tags", {})["tags"]
    assert entry["yaw"] == math.pi / 2 and entry["distance"] == 1 and entry["bearing"] == "right"
    raw.update(Location=1)
    for action in ("get_pose", "get_localization_quality"):
        assert card.dispatch(action, {})["code"] == "POSE_UNAVAILABLE"
    entry, = card.dispatch("list_tags", {})["tags"]
    assert "bearing" not in entry and "distance" not in entry
    assert card.dispatch("untag_place", {"name": "dock", "confirm": True})["status"] == "deleted"


@pytest.mark.parametrize("value", [None, True, math.nan, -0.1, 1.1])
def test_controlled_spatial_quality_requires_valid_confidence(spatial_card, value):
    card = spatial_card()
    card.navigation.pose.update(Confidence=value)
    assert card.dispatch("get_localization_quality", {})["code"] == "QUALITY_UNAVAILABLE"


@pytest.mark.parametrize("ratio,level", [(0.1, 1), (0.5, 1), (0.6, 0), (0.7, 2), (1, 2)])
def test_controlled_spatial_free_navigation_wire_arguments(spatial_card, monkeypatch, ratio, level):
    monkeypatch.setenv("S10_MOTION_ENABLED", "0")  # The servo switch does not select the tag backend.
    device = _load_device(monkeypatch)
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "gate"})["ok"]
    native = FakeNative({})
    card.navigation = device.S10NavigationPlugin(native)
    items = []

    def request(message_type, command, *args, **kwargs):
        if command == 0x00200001:
            return {"PatrolDevice": {"Items": {"Location": 0, "Relocation": 1,
                                                "PosX": 0, "PosY": 0, "Yaw": 0}}}
        assert command == 0x00100002
        items.extend(args[0]["Item"])
        return {"PatrolDevice": {"Items": {"ErrorCode": 0x2300}}}

    native.request = request
    monkeypatch.setattr(threading.Thread, "start", lambda thread: thread.run())
    for action, target in (("navigate_to_tag", {"tag_name": "gate"}),
                           ("navigate_to_pose", {"x": 1, "y": 2, "yaw": math.pi / 2})):
        result = card.dispatch(action, {**target, "speed": ratio, "confirm": True})
        assert result["status"] == "navigating" and result["action_id"] and result["action"] == action
    assert len(items) == 2
    for item, expected_level in zip(items, (1, level)):
        assert (item["PosX"], item["PosY"], item["AngleYaw"]) == (1, 2, pytest.approx(math.pi / 2))
        assert (item["NavMode"], item["ObsMode"], item["Speed"]) == (1, 0, expected_level)
        assert (item["Gait"], item["PointInfo"], item["Manner"]) == (0x3002, 1, 0)


@pytest.mark.parametrize("servo", ["0", "1"])
def test_tag_navigation_canvas_dispatches_one_native_goal(spatial_card, monkeypatch, servo):
    monkeypatch.setenv("S10_MOTION_ENABLED", servo)
    card = spatial_card()
    card.navigation.tag_navigation_io = object()  # A leftover preview adapter must not intercept goals.
    card.navigation.pose.update(PosZ=0.25)
    assert card.dispatch("tag_place", {"name": "gate"})["ok"]
    card.navigation.pose.update(PosX=0, PosY=0, PosZ=0, YawDegrees=0)
    assert card.dispatch("navigate_to_tag", {"tag_name": "gate", "confirm": False})["code"] == "INVALID_ARGUMENT"
    result = card.dispatch("navigate_to_tag", {"tag_name": "gate"})
    assert result["state"] == "accepted" and result["native_speed"] == 1
    assert card.navigation.goals == [dict(x=1, y=2, z=0.25, yaw_degrees=90, speed=1,
                                          autonomous=True, avoid_obstacles=True, confirm=True)]


@pytest.mark.parametrize("heading,x,y,goal_heading,reverse", [
    (0, -0.5, 0, 0, True), (0, -1.3, 0, 0, True),
    (0, -0.499, 0, 0, False), (0, -1.301, 0, 0, False),
    (0, 0, 0, 0, False), (0, 1, 0, 0, False), (90, 0, -1, 90, True),
    # Vary one constraint at a time: rear cone, lateral distance, terminal heading.
    (10, -0.6, 0, 10, True), (-10.01, -0.6, 0, -10.01, False),
    (0, -1, 0.12, 0, True), (0, -1, -0.121, 0, False),
    (0, -1, 0, -15, True), (0, -1, 0, 15.01, False),
    (179, 1, 0, -179, True), (-179, 1, 0, 179, True),
])
def test_tag_navigation_reverse_geometry(spatial_card, monkeypatch, heading, x, y, goal_heading, reverse):
    card = spatial_card()
    monkeypatch.setattr("spatial.time.sleep", lambda _: None)
    card.navigation.pose.update(PosX=x, PosY=y, YawDegrees=goal_heading)
    assert card.dispatch("tag_place", {"name": "B"})["ok"]
    card.navigation.pose.update(PosX=0, PosY=0, YawDegrees=heading)
    result = card.dispatch("navigate_to_tag", {"tag_name": "B", "speed": 1, "confirm": True})
    assert result["state"] == "accepted"
    assert result["native_navigation"] == ("straight_reverse" if reverse else "autonomous")
    expected = dict(x=x, y=y, z=0, yaw_degrees=goal_heading, speed=1,
                    autonomous=not reverse, avoid_obstacles=True, confirm=True)
    if reverse:
        expected["reverse"] = True
    assert card.navigation.goals == [expected]


@pytest.mark.parametrize("action,code,terminal", [
    ("navigate_to_tag", 0x2300, "completed"), ("navigate_to_tag", 0xA313, "error"),
    ("navigate_to_tag", 0x2302, "cancelled"), ("navigate_to_pose", 0x2300, "completed"),
    ("route", 0x2300, "completed"),
])
def test_tag_navigation_reverse_wire_and_no_retry(spatial_card, monkeypatch, action, code, terminal):
    # A short reverse leg must not change pose or route commands.
    device = _load_device(monkeypatch)
    card = spatial_card()
    x, y, yaw = 0.16, -1.16, 89.5
    card.navigation.pose.update(PosX=x, PosY=y, YawDegrees=yaw)
    assert card.dispatch("tag_place", {"name": "B"})["ok"]
    native = FakeNative({})
    nav = card.navigation = device.S10NavigationPlugin(native)
    sent, terminals = [], []

    def request(message_type, command, items=None, **kwargs):
        if command == 0x00200001:
            return {"PatrolDevice": {"Items": {"Location": 0, "Relocation": 2,
                    "PosX": 0, "PosY": 0, "Yaw": math.radians(103)}}}
        assert (message_type, command) == (0x00100003, 0x00100002)
        sent.append(items["Item"])
        return {"PatrolDevice": {"Items": {"ErrorCode": code}}}

    native.request = request
    nav._acp_callback = lambda aid, status, result: terminals.append(status)
    monkeypatch.setattr("spatial.time.sleep", lambda _: None)
    monkeypatch.setattr(threading.Thread, "start", lambda thread: thread.run())
    args = {
        "navigate_to_tag": dict(tag_name="B", speed=0.3),
        "navigate_to_pose": dict(x=x, y=y, yaw=math.radians(yaw), speed=0.3),
        "route": dict(waypoints=[dict(x=x, y=y, yaw_degrees=yaw)], speed=1, autonomous=True),
    }[action]
    result = card.dispatch(action, dict(args, confirm=True))
    assert result["state"] == "accepted"
    card.response_sent(result["action_id"])
    assert terminals == [terminal]
    [[item]] = sent
    assert (item["PosX"], item["PosY"], item["AngleYaw"]) == (x, y, pytest.approx(math.radians(yaw)))
    assert (item["Manner"], item["NavMode"]) == ((1, 0) if action == "navigate_to_tag" else (0, 1))
    assert (item["ObsMode"], item["Speed"], item["Gait"]) == (0, 1, 12290)


def test_tag_navigation_reverse_rejection_does_not_retry(spatial_card, monkeypatch):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "B"})["ok"]
    card.navigation.pose.update(PosY=3)
    dispatch = card.navigation.dispatch

    def reject(action, args):
        result = dispatch(action, args)
        return {"ok": False, "code": "ACTION_IN_PROGRESS"} if action == "goal" else result

    monkeypatch.setattr(card.navigation, "dispatch", reject)
    monkeypatch.setattr("spatial.time.sleep", lambda _: None)
    result = card.dispatch("navigate_to_tag", {"tag_name": "B", "confirm": True})
    assert result["code"] == "ACTION_IN_PROGRESS"
    [goal] = card.navigation.goals
    assert goal["reverse"] is True and goal["autonomous"] is False


def _stationary_line_snapshot():
    now = time.monotonic()
    motion = {"LinearX": -.014, "LinearY": -.038, "AngularZ": .005}
    basic = {"MotionState": 17, "Gait": 12290, "ControlUsageMode": 1,
             "HES": 0, "Charge": 0, "OTAStatus": 0}
    return {"connected": True, "report_received_at": {"1048577:15728640": now, "1048676:15728640": now},
            "reports": {"1048577:15728640": {"PatrolDevice": {"Items": {"MotionStatus": motion}}},
                        "1048676:15728640": {"PatrolDevice": {"Items": {"BasicStatus": basic}}}}}


@pytest.mark.parametrize("distance,entry,finish,reverse,eligible", [
    (1.71, 29.73, 28.67, True, True), (1.60, 30.90, 27.50, True, True),
    (1.63, -26.45, -31.75, False, True), (1.05, 0, 0, False, True),
    (.5, 40, -40, True, True), (1.9, -40, 40, False, True),
    (1.9001, 0, 0, True, False), (.4999, 0, 0, False, False),
    (1.5, 40.0001, 0, True, False), (1.5, 0, -40.0001, False, False),
    (1.5, 50, -50, True, False), (.83, -2, 60, True, False),
    (.83, -60, 2, False, False), (1, 90, -90, False, False),
])
def test_tag_line_preview_and_dispatch(spatial_card, monkeypatch, distance, entry, finish, reverse, eligible):
    monkeypatch.setenv("S10_TAG_LINE_MAP", "office")
    monkeypatch.setattr("spatial.time.sleep", lambda _: None)
    card = spatial_card()
    card.navigation.native = SimpleNamespace(snapshot=_stationary_line_snapshot)
    # Cross the wrap boundary and translate away from the coordinate origin.
    heading = 179
    bearing = math.radians(heading + entry + (180 if reverse else 0))
    x, y = 2 + distance * math.cos(bearing), 3 + distance * math.sin(bearing)
    end = math.remainder(heading + entry + finish, 360)
    card.navigation.pose.update(PosX=x, PosY=y, YawDegrees=end)
    assert card.dispatch("tag_place", {"name": "goal"})["ok"]
    card.navigation.pose.update(PosX=2, PosY=3, YawDegrees=heading)
    dispatch = card.navigation.dispatch

    def with_status(action, args):
        if action == "status":
            return {"PatrolDevice": {"Items": {"Status": 0, "RemainingCnt": 0, "ErrorCode": 0x2300}}}
        return dispatch(action, args)

    monkeypatch.setattr(card.navigation, "dispatch", with_status)
    preview = card.dispatch("list_tags", {})["tags"][0]["line_preview"]
    assert preview["eligible"] is eligible and not card.navigation.goals
    result = card.dispatch("navigate_to_tag", {"tag_name": "goal", "speed": 1, "confirm": True})
    if not eligible:
        assert result["code"] == "LINE_NOT_ELIGIBLE" and not card.navigation.goals
        return
    assert result["line_plan"] == preview
    assert result["native_navigation"] == ("straight_reverse" if reverse else "straight_forward")
    assert (preview["entry_turn_deg"], preview["exit_turn_deg"]) == pytest.approx((entry, finish))
    assert card.navigation.goals == [dict(x=x, y=y, z=0, yaw_degrees=end, speed=1, reverse=reverse,
                                          autonomous=False, avoid_obstacles=True, confirm=True)]


@pytest.mark.parametrize("reverse,code,terminal", [
    (True, 0x2300, "completed"), (True, 0xA313, "error"), (True, 0x2302, "cancelled"),
    (False, 0x2300, "completed"),
])
def test_tag_line_wire_one_goal(spatial_card, monkeypatch, reverse, code, terminal):
    monkeypatch.setenv("S10_TAG_LINE_MAP", "office")
    monkeypatch.setattr("spatial.time.sleep", lambda _: None)
    card = spatial_card()
    device = _load_device(monkeypatch)
    sign = -1 if reverse else 1
    card.navigation.pose.update(PosX=sign * 1.48, PosY=sign * .85, YawDegrees=58)
    assert card.dispatch("tag_place", {"name": "target"})["ok"]
    native = FakeNative({})
    native.snapshot = _stationary_line_snapshot
    card.navigation = device.S10NavigationPlugin(native)
    sent, terminals = [], []

    def request(message_type, command, items=None, **kwargs):
        if command == 0x00200001:
            return {"PatrolDevice": {"Items": {"Location": 0, "Relocation": 2,
                                                "PosX": 0, "PosY": 0, "Yaw": 0}}}
        if command == 0x00100001:
            return {"PatrolDevice": {"Items": {"Status": 0, "RemainingCnt": 0, "ErrorCode": 0}}}
        assert (message_type, command) == (0x00100003, 0x00100002)
        sent.append(items["Item"])
        return {"PatrolDevice": {"Items": {"ErrorCode": code}}}

    native.request = request
    card.navigation._acp_callback = lambda aid, status, result: terminals.append(status)
    monkeypatch.setattr(threading.Thread, "start", lambda thread: thread.run())
    result = card.dispatch("navigate_to_tag", {"tag_name": "target", "confirm": True})
    assert result["state"] == "accepted"
    card.response_sent(result["action_id"])
    assert terminals == [terminal]
    [[item]] = sent
    assert (item["Manner"], item["NavMode"], item["ObsMode"]) == (int(reverse), 0, 0)
    assert (item["Speed"], item["Gait"], item["PointInfo"]) == (1, 12290, 1)
    assert (item["PosX"], item["PosY"], item["AngleYaw"]) == (sign * 1.48, sign * .85, math.radians(58))


@pytest.mark.parametrize("state", [
    {"Status": 3, "RemainingCnt": 0, "ErrorCode": 0},
    {"Status": 0, "RemainingCnt": 1, "ErrorCode": 0},
    {"Status": 0, "RemainingCnt": 0, "ErrorCode": 0xA313},
    {"Status": False, "RemainingCnt": 0, "ErrorCode": 0}, {}, None,
])
def test_tag_line_refuses_unknown_or_busy_navigation(spatial_card, monkeypatch, state):
    monkeypatch.setenv("S10_TAG_LINE_MAP", "office")
    monkeypatch.setattr("spatial.time.sleep", lambda _: None)
    card = spatial_card()
    card.navigation.native = SimpleNamespace(snapshot=_stationary_line_snapshot)
    assert card.dispatch("tag_place", {"name": "target"})["ok"]
    card.navigation.pose.update(PosY=3)
    dispatch = card.navigation.dispatch

    def with_status(action, args):
        if action == "status":
            if state is None:
                raise TimeoutError()
            return {"PatrolDevice": {"Items": state}}
        return dispatch(action, args)

    monkeypatch.setattr(card.navigation, "dispatch", with_status)
    assert card.dispatch("navigate_to_tag", {"tag_name": "target"})["code"] == "NAV_NOT_IDLE"
    assert not card.navigation.goals


def test_tag_line_preview_never_arms_a_later_goal(spatial_card, monkeypatch):
    monkeypatch.setenv("S10_TAG_LINE_MAP", "office")
    card = spatial_card()
    card.navigation.native = SimpleNamespace(snapshot=_stationary_line_snapshot)
    assert card.dispatch("tag_place", {"name": "target"})["ok"]
    card.navigation.pose.update(PosY=3.899)
    assert card.dispatch("list_tags", {})["tags"][0]["line_preview"]["eligible"]
    changes = iter([3.901, 3.899])
    monkeypatch.setattr("spatial.time.sleep", lambda _: card.navigation.pose.update(PosY=next(changes)))
    assert card.dispatch("navigate_to_tag", {"tag_name": "target"})["code"] == "LINE_NOT_ELIGIBLE"
    assert not card.navigation.goals


@pytest.mark.parametrize("fault", [
    "lost", "frozen", "stale", "rolling", "sideways", "spinning", "estop", "charging",
    "wrong_gait", "normal_mode", "changed_map", "last_pose", "last_motion", "stop",
])
def test_tag_line_must_remain_ready_through_dispatch(spatial_card, monkeypatch, fault):
    monkeypatch.setenv("S10_TAG_LINE_MAP", "office")
    monkeypatch.setattr("spatial.time.sleep", lambda _: None)
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "target"})["ok"]
    card.navigation.pose.update(PosY=3)
    initial = _stationary_line_snapshot()
    values = {"rolling": ("LinearX", .08), "sideways": ("LinearY", -.12), "spinning": ("AngularZ", .09)}
    settings = {"estop": ("HES", 1), "charging": ("Charge", 1), "wrong_gait": ("Gait", 4097),
                "normal_mode": ("ControlUsageMode", 0)}
    dispatch = card.navigation.dispatch
    last_check = False

    def snapshot():
        snap = _stationary_line_snapshot()
        if fault == "frozen":
            return initial
        if fault == "lost":
            snap["connected"] = False
        if fault == "stale":
            snap["report_received_at"]["1048577:15728640"] -= 1
        if fault in values or (fault == "last_motion" and last_check):
            key, value = values.get(fault, ("LinearX", .10))
            snap["reports"]["1048577:15728640"]["PatrolDevice"]["Items"]["MotionStatus"][key] = value
        if fault in settings:
            key, value = settings[fault]
            snap["reports"]["1048676:15728640"]["PatrolDevice"]["Items"]["BasicStatus"][key] = value
        return snap

    def with_status(action, args):
        nonlocal last_check
        if action == "status":
            last_check = True
            if fault == "last_pose":
                card.navigation.pose.update(PosY=3.2)
            if fault == "stop":
                card.stop()
            return {"PatrolDevice": {"Items": {"Status": 0, "RemainingCnt": 0, "ErrorCode": 0}}}
        return dispatch(action, args)

    card.navigation.native = SimpleNamespace(snapshot=snapshot)
    monkeypatch.setattr(card.navigation, "dispatch", with_status)
    if fault == "changed_map":
        inventory = iter([card._map_inventory(), None])
        monkeypatch.setattr(card, "_map_inventory", lambda: next(inventory))
    reply = card.dispatch("navigate_to_tag", {"tag_name": "target"})
    assert reply["code"] == {"changed_map": "MAP_CHANGED", "stop": "CANCELLED"}.get(fault, "UNSTABLE_START")
    assert not card.navigation.goals


def test_tag_line_exact_map_and_no_per_call_override(spatial_card, monkeypatch):
    monkeypatch.setenv("S10_TAG_LINE_MAP", "office-other")
    monkeypatch.setattr("spatial.time.sleep", lambda _: None)
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "target"})["ok"]
    card.navigation.pose.update(PosY=3.7)
    assert "line_preview" not in card.dispatch("list_tags", {})["tags"][0]
    for key in ("reverse", "line_map", "line_plan", "autonomous"):
        assert card.dispatch("navigate_to_tag", {"tag_name": "target", key: True})["code"] == "INVALID_ARGUMENT"
    assert not card.navigation.goals
    assert card.dispatch("navigate_to_tag", {"tag_name": "target"})["native_navigation"] == "autonomous"


@pytest.mark.parametrize("last_y,code", [(2.51, None), (2.60, "UNSTABLE_START"), (None, "CANCELLED")])
def test_tag_navigation_reverse_waits_for_final_sample(spatial_card, monkeypatch, last_y, code):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "B"})["ok"]
    first_y = 2.51 if code else 2.49
    card.navigation.pose.update(PosY=first_y)
    readings = iter([first_y, last_y])

    def settle(_):
        y = next(readings)
        if y is None:
            card.stop()
        else:
            card.navigation.pose.update(PosY=y)

    monkeypatch.setattr("spatial.time.sleep", settle)
    result = card.dispatch("navigate_to_tag", {"tag_name": "B", "confirm": True})
    if code:
        assert result["code"] == code and not card.navigation.goals
    else:
        [goal] = card.navigation.goals
        assert goal["reverse"] is True


@pytest.mark.parametrize("change", [{"PosX": 1.06}, {"YawDegrees": 95}, {"Location": 1}, {"Relocation": 0}])
def test_tag_navigation_rejects_unstable_start(spatial_card, monkeypatch, change):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "gate"})["ok"]
    monkeypatch.setattr("spatial.time.sleep", lambda _: card.navigation.pose.update(change))
    result = card.dispatch("navigate_to_tag", {"tag_name": "gate", "confirm": True})
    assert result["code"] == "UNSTABLE_START" and not card.navigation.goals


def test_tag_navigation_stop_during_settle_prevents_dispatch(spatial_card, monkeypatch):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "gate"})["ok"]
    monkeypatch.setattr("spatial.time.sleep", lambda _: card.stop())
    result = card.dispatch("navigate_to_tag", {"tag_name": "gate", "confirm": True})
    assert result["code"] == "CANCELLED" and not card.navigation.goals


@pytest.mark.parametrize("point_type", [0, 1, 2, 3, 4, "0", "1", "", None, False, True])
def test_spatial_navigation_isolates_native_point_type(spatial_card, point_type):
    card = spatial_card()
    card.dispatch("tag_place", {"name": "dock"})
    for action, target in (("navigate_to_tag", {"tag_name": "dock"}),
                           ("navigate_to_pose", {"x": 1, "y": 2})):
        args = dict(target, speed=0.3, mode=0, confirm=True)
        expected = card.dispatch(action, args)["args"]
        result = card.dispatch(action, dict(args, gait="navigation_flat", point_type=point_type))
        assert result["args"] == expected
        assert expected["speed"] == 1 and expected["avoid_obstacles"] is True
        assert not {"gait", "point_type"}.intersection(expected)


@pytest.mark.parametrize("legacy", [
    {}, {"map_name": ""}, {"map_name": "office"}, {"name": ""}, {"name": "A"},
    {"map_name": "office", "name": "A"},
])
def test_spatial_navigation_accepts_only_matching_canvas_context(spatial_card, legacy):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "A"})["ok"]
    result = card.dispatch("navigate_to_tag", {
        "tag_name": "A", "speed": 0.3, "mode": 0, "confirm": True, **legacy,
    })
    assert result["status"] == "navigating"
    assert result["target"] == "A"
    assert card.navigation.goals[0]["x"] == 1


@pytest.mark.parametrize("legacy", [{"map_name": "other"}, {"name": "B"}])
def test_spatial_navigation_rejects_conflicting_canvas_context(spatial_card, legacy):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "A"})["ok"]
    result = card.dispatch("navigate_to_tag", {
        "tag_name": "A", "speed": 0.3, "mode": 0, "confirm": True, **legacy,
    })
    assert result["code"] == "INVALID_ARGUMENT"
    assert card.navigation.goals == []


def test_spatial_mapping_rejects_existing_map_name(spatial_card, monkeypatch):
    card = spatial_card()
    calls = []
    inventory = {"active_map": "office", "maps": [
        {"name": "office", "is_valid": True, "is_active": True},
    ]}

    def run(args):
        calls.append(args)
        return {"ok": True, "data": inventory}

    monkeypatch.setattr(card, "_run_drmap", run)
    result = card.dispatch("start_mapping", {"map_name": "office", "no_activate": True})
    assert result["code"] == "MAP_EXISTS"
    assert calls == [["--format", "json", "map", "list"]]


@pytest.mark.parametrize("mode", [0, 0.0, "0", "0.0"])
def test_spatial_canvas_free_mode(spatial_card, mode):
    card = spatial_card()
    card.dispatch("tag_place", {"name": "a"})
    for action, target in (("navigate_to_tag", {"tag_name": "a"}),
                           ("navigate_to_pose", {"x": 1, "y": 2})):
        args = dict(target, speed=0.3, confirm=True)
        expected = card.dispatch(action, args)["args"]
        result = card.dispatch(action, dict(args, mode=mode, point_type="0", gait="navigation_flat"))
        assert result["args"] == expected
        assert expected["avoid_obstacles"] is True and expected["speed"] == 1


@pytest.mark.parametrize("invalid", [{"mode": "1"}, {"mode": 0.1}, {"mode": ""}, {"mode": None},
                                      {"mode": True}, {"mode": "0", "avoid_obstacles": False},
                                      {"gait": "navigation_stairs"}, {"point_type": 0, "avoid_obstacles": False},
                                      {"point_type": "1", "gait": "navigation_stairs"},
                                      {"map_name": "other", "name": "old", "gait": "navigation_flat", "point_type": 1},
                                      {"mode": 1}, {"mode": 2}, {"mode": False}, {"speed": True},
                                      {"speed": 0}, {"speed": 1.1}, {"precise": True},
                                      {"ignore_dynamic_obstacles": True}, {"avoid_obstacles": False}])
def test_controlled_spatial_unsupported_options_never_move(spatial_card, invalid):
    card = spatial_card()
    card.dispatch("tag_place", {"name": "dock"})
    for action, target in (("navigate_to_tag", {"tag_name": "dock"}),
                           ("navigate_to_pose", {"x": 1, "y": 2})):
        assert card.dispatch(action, {**target, **invalid, "confirm": True})["code"] == "INVALID_ARGUMENT"
    assert card.navigation.goals == []


def test_controlled_spatial_native_speed_and_stop_response(spatial_card):
    card = spatial_card()
    goal = {"x": 1, "y": 2, "yaw_degrees": 0, "confirm": True}
    assert card.dispatch("goal", dict(goal, speed=0.5))["code"] == "INVALID_ARGUMENT"
    assert card.dispatch("goal", dict(goal, speed=1))["args"]["speed"] == 1


@pytest.mark.parametrize("active", [False, True])
@pytest.mark.parametrize("code, status", [
    (0, "cancel_requested"), ("0", "cancel_requested"), ("0x0", "cancel_requested"),
    (0x2300, "completed"), ("0x2302", "cancelled"), ("8962", "cancelled"),
    (1, None), (None, None), ("invalid", None), (TimeoutError("timeout"), None),
])
def test_spatial_cancel_response(spatial_card, monkeypatch, active, code, status):
    device = _load_device(monkeypatch)
    card = spatial_card()
    nav = card.navigation = device.S10NavigationPlugin(FakeNative({}))
    events = []
    nav._acp_callback = lambda *args: events.append(args)
    if active:
        nav._active_goal = pending = device._NavigationActionId(nav)

    def request(*args):
        assert args == (0x00100003, 0x00100004)
        if isinstance(code, Exception):
            raise code
        return {"PatrolDevice": {"Items": {} if code is None else {"ErrorCode": code}}}

    nav.native.request = request
    reply = card.dispatch("stop_nav", {"confirm": True})
    if status:
        assert reply["status"] == status
    else:
        assert reply["code"] == "CANCEL_FAILED" and reply["ok"] is False
    assert not events
    if active:
        nav.response_sent(pending)
        expected = "completed" if status == "completed" else "cancelled" if status else "error"
        assert len(events) == 1 and events[0][:2] == (pending, expected)


def test_controlled_spatial_delete_only_removes_verified_map_tags(spatial_card, monkeypatch):
    card = spatial_card()
    inventory = card._map_inventory()
    card.dispatch("tag_place", {"name": "dock"})
    inventory["maps"][0]["is_active"] = False
    inventory["maps"].append({"name": "other", "is_valid": True, "is_active": True})
    inventory["active_map"] = "other"
    card.dispatch("tag_place", {"name": "dock"})
    args = {"map_name": "office", "confirm": True}
    assert card.dispatch("delete_map", args)["code"] == "MAP_NOT_VERIFIED"
    assert "office" in card._tags["maps"]
    run = card._run_drmap

    def delete(argv):
        if argv == ["map", "delete", "office"]:
            inventory["maps"].pop(0)
            return {"ok": True}
        return run(argv)

    monkeypatch.setattr(card, "_run_drmap", delete)
    assert card.dispatch("delete_map", args)["status"] == "deleted"
    assert list(spatial_card()._tags["maps"]) == ["other"]
    assert json.loads(Path(card.tags_file).read_text())["active_map"] == "other"


def test_controlled_spatial_no_activate_keeps_previous_tags(spatial_card):
    card = spatial_card()
    assert card.select_map("office")["ok"]
    assert card.dispatch("tag_place", {"name": "dock"})["ok"]
    before = card.dispatch("list_tags", {})
    assert before["map"] == "office" and before["tags"][0]["name"] == "dock"
    assert card.dispatch("mapping_start", {
        "map_name": "survey", "no_activate": True, "confirm": True,
    })["ok"]
    # No matching live SLAM sample is available, so the old localized pose must not be reused.
    assert card.dispatch("tag_place", {"name": "blocked"})["code"] == "POSE_UNAVAILABLE"
    pending = card.dispatch("list_tags", {})
    assert pending["pending"] is True and pending["tag_names"] == [] and pending["tags"] == []
    stopped = card.dispatch("mapping_stop", {"confirm": True})
    assert stopped["ok"] and stopped["new_maps"] == ["survey-1234"]
    assert stopped["active_map"] == "office"
    assert card.dispatch("list_tags", {}) == before
    assert spatial_card().dispatch("list_tags", {}) == before
    assert card.dispatch("map_activate", {"map_name": "survey-1234", "confirm": True})["ok"]
    assert spatial_card().dispatch("list_tags", {}) == {
        "ok": True, "map": "survey-1234", "tags": [], "tag_count": 0, "tag_names": [], "tag_summary": [],
    }


def test_controlled_spatial_pose_schema_exposes_radians(spatial_card):
    card = spatial_card()
    schema = card.get_tool()["inputSchema"]
    params = schema["x-action-params"]["navigate_to_pose"]["params"]
    assert "yaw" in params and schema["properties"]["yaw"]["type"] == "number"
    result = card.dispatch("navigate_to_pose", {"x": 1, "y": 2, "yaw": math.pi / 2, "confirm": True})
    assert result["args"]["yaw_degrees"] == pytest.approx(90)


def test_controlled_spatial_navigation_aliases_wait_for_completion(spatial_card):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "dock"})["ok"]
    actions = card.get_tool()["inputSchema"]["x-completion"]["actions"]
    for action, args in (("navigate_to_tag", {"tag_name": "dock"}),
                         ("navigate_to_pose", {"x": 1, "y": 2, "yaw": 0})):
        result = card.dispatch(action, {**args, "confirm": True})
        assert result["state"] == "accepted" and result["action_id"]
        assert action in actions
    assert {"goal", "route"} <= set(actions)
    assert "status" not in actions and "cancel" not in actions


def test_controlled_spatial_external_switch_and_restart(spatial_card):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "dock"})["ok"]
    inventory = card._map_inventory()
    inventory.update(active_map="lobby", maps=[{"name": "lobby", "is_valid": True, "is_active": True}])
    assert card.dispatch("navigate_to_tag", {"tag_name": "dock", "confirm": True})["code"] == "NOT_FOUND"
    assert card.navigation.goals == []
    card.navigation.pose["PosX"] = 3
    assert card.dispatch("tag_place", {"name": "dock"})["ok"]
    assert spatial_card().dispatch("list_tags", {})["tags"][0]["x"] == 3
    inventory.update(active_map="office", maps=[{"name": "office", "is_valid": True, "is_active": True}])
    assert spatial_card().dispatch("list_tags", {})["tags"][0]["x"] == 1
    inventory["maps"][0]["is_valid"] = False
    assert card.dispatch("list_tags", {})["code"] == "MAP_UNAVAILABLE"
    assert card.dispatch("navigate_to_tag", {"tag_name": "dock", "confirm": True})["code"] == "MAP_UNAVAILABLE"
    assert card.navigation.goals == []


@pytest.mark.parametrize("fields", [
    {"Location": 1, "Confidence": 0.99}, {"Location": None}, {"Location": False},
    {"Relocation": 0}, {"Relocation": 3}, {"Relocation": 4},
    {"PosX": math.nan}, {"PosY": math.inf}, {"YawDegrees": None},
])
def test_controlled_spatial_rejects_bad_localization(spatial_card, fields):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "dock"})["ok"]
    card.navigation.pose.update(fields)
    for action in ("tag_place", "navigate_to_tag", "navigate_to_pose", "goal", "route"):
        result = card.dispatch(action, {"name": "bad", "tag_name": "dock", "confirm": True})
        assert result["code"] == "POSE_UNAVAILABLE"
    assert card.navigation.goals == []
    assert [t["name"] for t in card.dispatch("list_tags", {})["tags"]] == ["dock"]


def test_controlled_spatial_tag_writes_are_transactional(spatial_card, monkeypatch):
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "dock"})["ok"]
    card.navigation.pose.update(PosX=3, Relocation=2)
    assert card.dispatch("tag_place", {"name": "dock"})["code"] == "TAG_EXISTS"
    assert card.dispatch("tag_place", {"name": "dock", "overwrite": True})["tag"]["x"] == 3
    before = card.dispatch("list_tags", {})

    def fail(*args):
        raise OSError("disk full")

    monkeypatch.setattr(Path, "replace", fail)
    assert card.dispatch("tag_place", {"name": "new"})["code"] == "PERSISTENCE_FAILED"
    assert card.dispatch("untag_place", {"name": "dock", "confirm": True})["code"] == "PERSISTENCE_FAILED"
    reloaded = spatial_card()
    reloaded.navigation.pose.update(card.navigation.pose)
    assert card.dispatch("list_tags", {}) == before == reloaded.dispatch("list_tags", {})
    assert card.dispatch("navigate_to_tag", {"tag_name": "new", "confirm": True})["code"] == "NOT_FOUND"


def test_controlled_spatial_corrupt_storage_is_preserved(spatial_card):
    path = Path(spatial_card().tags_file)
    path.write_text("{", encoding="utf-8")
    card = spatial_card()
    assert card.dispatch("tag_place", {"name": "dock"})["code"] == "PERSISTENCE_FAILED"
    assert card.dispatch("list_tags", {})["code"] == "PERSISTENCE_FAILED"
    assert path.read_text(encoding="utf-8") == "{"


def test_controlled_spatial_stale_map_not_reported_as_success(spatial_card, monkeypatch):
    card = spatial_card()
    inventory = card._map_inventory()
    monkeypatch.setattr(card, "_map_inventory", lambda: inventory)
    monkeypatch.setattr(card, "_run_drmap", lambda args: {"ok": True})
    assert card.select_map("other")["code"] == "MAP_NOT_VERIFIED"
    assert card.dispatch("mapping_start", {"confirm": True})["ok"]
    assert card.dispatch("mapping_stop", {"confirm": True})["code"] == "MAP_NOT_VERIFIED"
    assert card.dispatch("delete_map", {"map_name": "office", "confirm": True})["code"] == "MAP_UNAVAILABLE"


@pytest.mark.parametrize("action", ["cancel", "stop_nav"])
def test_controlled_spatial_cancel_defaults_to_true_and_rejects_invalid_confirmation(spatial_card, action):
    card = spatial_card()
    calls = []

    def dispatch(name, args):
        assert args["confirm"] is True
        calls.append(name)
        return {"state": "cancel_sent"}

    card.navigation.dispatch = dispatch
    epoch = card._cancel_epoch
    for args in ({"confirm": False}, {"confirm": 1}, {"confirm": "true"}, {"confirm": None}):
        assert card.dispatch(action, args)["code"] == "INVALID_ARGUMENT"
    assert calls == [] and card._cancel_epoch == epoch
    with card._spatial_lock:
        for count, args in enumerate(({}, {"confirm": True}), 1):
            assert card.dispatch(action, args) == {"state": "cancel_sent"}
            assert calls == ["cancel"] * count and card._cancel_epoch == epoch + count


def test_controlled_spatial_interrupt_hook_can_cancel(spatial_card):
    card = spatial_card()
    hook = card.get_tool()["inputSchema"]["x-hooks"]["on_interrupt_motion"]
    card.navigation.dispatch = lambda action, args: {"action": action}
    assert hook == {"action": "stop_nav", "params": {"confirm": True}}
    assert card.dispatch(hook["action"], hook.get("params", {})) == {"action": "cancel"}


@pytest.mark.parametrize("code, expected", [(0x2300, "completed"), (0xA313, "error"), (0x2302, "cancelled")])
@pytest.mark.parametrize("goal", [{"action": "navigate_to_pose", "x": 1, "y": 2, "yaw": 0},
                                  {"action": "navigate_to_tag", "tag_name": "gate"}])
def test_controlled_spatial_fast_completion_waits_for_mcp_reply(monkeypatch, spatial_card, code, expected, goal):
    import io
    from common.vendor_runtime import DriverBundle, make_handler

    device = _load_device(monkeypatch)
    card = spatial_card()
    if goal["action"] == "navigate_to_tag":
        assert card.dispatch("tag_place", {"name": "gate"})["ok"]
    native = FakeNative({})
    nav = card.navigation = device.S10NavigationPlugin(native)
    bundle = DriverBundle([card])
    events = []

    def request(message_type, command, *args, **kwargs):
        if command == 0x00200001:
            return {"PatrolDevice": {"Items": {"Location": 0, "Relocation": 1,
                                                "PosX": 1, "PosY": 2, "Yaw": 0}}}
        assert command == 0x00100002
        return {"PatrolDevice": {"Items": {"ErrorCode": code}}}

    native.request = request
    nav._acp_callback = lambda aid, status, result: events.append((status, str(aid)))
    # Force the terminal result before dispatch returns, without a timing-dependent sleep.
    monkeypatch.setattr(threading.Thread, "start", lambda thread: thread.run())
    handler_cls = make_handler(lambda: bundle, "s10", "s10")
    handler = handler_cls.__new__(handler_cls)
    rpc = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
           "params": {"name": "controlled_spatial", "arguments": {**goal, "confirm": True}}}
    body = json.dumps(rpc).encode()
    handler.path = "/mcp"
    handler.rfile = io.BytesIO(body)
    handler.headers = {"Content-Length": str(len(body))}

    def sent(status, payload):
        assert status == 200
        reply = json.loads(payload["result"]["content"][0]["text"])
        assert reply["state"] == "accepted"
        events.append(("sent", reply["action_id"]))

    handler.send_json = sent
    handler.do_POST()
    assert [event[0] for event in events] == ["sent", expected]
    assert events[0][1] == events[1][1]


def test_controlled_spatial_stop_during_map_lookup(spatial_card, monkeypatch):
    card = spatial_card()
    inventory = card._map_inventory()

    def lookup():
        assert card.dispatch("stop", {})["state"] == "idle"
        return inventory

    monkeypatch.setattr(card, "_map_inventory", lookup)
    result = card.dispatch("navigate_to_pose", {"x": 1, "y": 2, "confirm": True})
    assert result["code"] == "CANCELLED"
    assert card.navigation.stopped and not card.navigation.goals


def test_controlled_spatial_stop_cancels_owned_goal_once(monkeypatch, spatial_card):
    device = _load_device(monkeypatch)
    card = spatial_card()
    nav = card.navigation = device.S10NavigationPlugin(FakeNative({}))
    nav.native.request = lambda *args: {"ErrorCode": 0x2302}
    nav._active_goal = pending = device._NavigationActionId(nav)
    nav.response_sent(pending)
    events = []
    monkeypatch.setattr(device, "_notify_acp_async", lambda *args: events.append(args))
    assert card.dispatch("stop", {}) == {"state": "idle"}
    card.stop()
    assert not nav.is_moving()
    assert len(events) == 1 and events[0][:2] == (pending, "cancelled")
    assert events[0][-1] == "controlled_spatial"


def test_controlled_spatial_sanitizes_and_bounds_remote_output(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    from spatial import S10ControlledSpatialPlugin

    result = SimpleNamespace(returncode=2, stdout="map\x1b[31mname", stderr="x\x00y" * 2000)
    monkeypatch.setattr(subprocess, "run", lambda *args, **kwargs: result)
    plugin = S10ControlledSpatialPlugin({"basic_server": {"host": "10.21.33.103"},
                                         "controlled_spatial": {"mode": "ssh", "ssh_host": "10.21.33.106"}})
    response = plugin.dispatch("map_disk", {})
    assert response["code"] == "DRMAP_FAILED"
    assert "\x1b" not in response["stdout"]
    assert "\\x1b" in response["stdout"]
    assert "\\x00" in response["stderr"]
    assert len(response["stderr"]) <= 512


def test_sensor_card_stop_start_keeps_shared_tcp_client_alive(monkeypatch):
    device = _load_device(monkeypatch)

    class LifecycleNative(FakeNative):
        def __init__(self):
            super().__init__({})
            self.closed = False
            self.start_count = 0
            self.close_count = 0

        def start(self):
            self.start_count += 1

        def close(self):
            self.closed = True
            self.close_count += 1

    native = LifecycleNative()
    plugin = device.S10StatePlugin(native)
    assert plugin.dispatch("stop", {"_tool_name": "imu"}) == {"state": "idle"}
    assert not native.closed
    assert plugin.dispatch("start", {"_tool_name": "imu"}) == {"state": "running"}
    assert native.start_count == 1
    assert native.close_count == 0


def test_dangerous_s10_commands_require_literal_confirmation(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    cases = [
        (device.S10NavigationPlugin(native), "goal"),
        (device.S10NavigationPlugin(native), "localize"),
        (device.S10ChargePlugin(native), "start_charging"),
        (device.S10ChargePlugin(native), "stop_charging"),
    ]
    for plugin, action in cases:
        for confirm in (None, False, "true", 1):
            args = {} if confirm is None else {"confirm": confirm}
            result = plugin.dispatch(action, args)
            assert result["code"] == "INVALID_ARGUMENT", (action, confirm, result)
    assert native.calls == []


def test_loco_mode_changes_require_literal_confirmation(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10MotionPlugin(native)
    for action, args in (("damp", {}), ("gait", {"gait": "basic_flat"}),
                         ("mode", {"mode": "navigation"})):
        for confirm in (None, False, "true", 1):
            request = dict(args)
            if confirm is not None:
                request["confirm"] = confirm
            assert plugin.dispatch(action, request)["code"] == "INVALID_ARGUMENT"
    assert native.calls == []
    assert plugin.dispatch("mode", {"mode": "navigation", "confirm": True})["state"] == "sent"


def test_navigation_vendor_state_codes_are_not_misclassified(monkeypatch):
    device = _load_device(monkeypatch)
    terminal = device.S10NavigationPlugin._navigation_terminal
    for state in ("0", "2", "3", "255"):
        assert terminal({"NavigationState": state}) is None
    assert terminal({"NavigationState": "4"})[0] == "completed"
    assert terminal({"NavigationState": "5"}) is None
    assert terminal({"NavStatus": {"Status": 3, "ErrorCode": 0}}) is None
    assert terminal({"NavStatus": {"Status": 4, "ErrorCode": 0}})[0] == "completed"
    assert terminal({"NavStatus": {"Status": 0, "ErrorCode": "0x2302"}})[0] == "cancelled"
    assert terminal({"NavStatus": {"Status": 0, "ErrorCode": "0x2300"}})[0] == "completed"


def test_loco_servo_defaults_to_dry_run_and_explicit_live_start_requires_permission(monkeypatch):
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    device = _load_device(monkeypatch)
    from loco_servo import S10LocoServoPlugin, build_descriptor
    from common.control import parse_descriptor

    class Process:
        def is_alive(self):
            return True

    class Subscriber:
        def __init__(self, *_args):
            self._process = Process()

        def latest(self):
            return None

        def stop(self):
            pass

    monkeypatch.setattr("loco_servo.CoreSubscriber", lambda *_args: Subscriber())

    plugin = S10LocoServoPlugin(FakeNative({}), ros2=object())
    assert parse_descriptor(build_descriptor()).mode == "twist"
    assert "groups" not in build_descriptor()
    definition = plugin.get_tool()
    assert definition["name"] == "loco_servo"
    assert definition["inputSchema"]["x-resource"] == "base"
    assert definition["topic_in"][0]["format"] == "control/velocity"
    descriptor = build_descriptor()
    assert descriptor["limits"]["lower"] == [-.6, 0, 0, 0, 0, -1.0]
    assert descriptor["limits"]["upper"] == [.6, 0, 0, 0, 0, 1.0]
    assert "groups" not in descriptor
    assert plugin.dispatch("info", {})["dry_run"] is True
    assert plugin.dispatch("unknown", {}) is None
    assert plugin.dispatch("config", {"dry_run": False, "confirm": False})["code"] == "CONFIRM_REQUIRED"
    monkeypatch.setenv("S10_MOTION_ENABLED", "0")
    denied = plugin.dispatch("config", {"dry_run": False, "confirm": True})
    assert denied["code"] == "MOTION_DISABLED"
    assert plugin.dispatch("info", {})["dry_run"] is True
    denied_start = plugin.dispatch("start", {"input_topic": "/policy/velocity", "dry_run": False, "confirm": True})
    assert denied_start["state"] == "error"
    assert "S10_MOTION_ENABLED" in denied_start["message"]
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    result = plugin.dispatch("start", {"input_topic": "/policy/velocity", "dry_run": False, "confirm": True})
    assert result["state"] == "ready"
    assert plugin.dispatch("info", {})["dry_run"] is False
    plugin.stop()
    assert plugin.dispatch("info", {})["dry_run"] is False


def test_loco_servo_refuses_to_start_while_navigation_owns_base(monkeypatch):
    device = _load_device(monkeypatch)
    from loco_servo import S10LocoServoPlugin

    plugin = S10LocoServoPlugin(FakeNative({}), ros2=object())
    plugin.attach_navigation(SimpleNamespace(is_moving=lambda: True))

    result = plugin.dispatch("start", {"input_topic": "/policy/velocity", "dry_run": True})

    assert result["state"] == "error"
    assert "navigation" in result["message"]


@pytest.mark.parametrize("dry_run", [False, True])
def test_loco_servo_start_subscribes_before_entering_navigation(monkeypatch, dry_run):
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    from loco_servo import S10LocoServoPlugin

    native = FakeNative({})
    expected = [] if dry_run else [
        ((0x00100002, 0x00500002, {"Mode": 1}), {}),
        ((0x00100001, 0x00300002, {"GaitParam": 0x3002}), {}),
    ]

    def subscribe(*_args):
        assert native.calls == []
        return SimpleNamespace(_process=SimpleNamespace(is_alive=lambda: True), stop=lambda: None)

    monkeypatch.setattr("loco_servo.CoreSubscriber", subscribe)
    plugin = S10LocoServoPlugin(native, ros2=object())
    monkeypatch.setattr(plugin, "_read_loop", lambda: None)
    try:
        result = plugin.dispatch("start", {"input_topic": "/policy/velocity", "dry_run": dry_run, "confirm": True})
        assert result["state"] == "ready"
        assert native.calls == expected
        assert plugin.dispatch("start", {"input_topic": "/policy/velocity"})["state"] == "error"
        assert native.calls == expected
    finally:
        plugin.stop()


@pytest.mark.parametrize("failed_command", [0x00500002, 0x00300002])
@pytest.mark.parametrize("failure", ["exception", "rejected"])
def test_loco_servo_navigation_setup_failure_does_not_arm(monkeypatch, failed_command, failure):
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    from loco_servo import S10LocoServoPlugin

    class Native(FakeNative):
        def send(self, message_type, command, items):
            super().send(message_type, command, items)
            if command == failed_command:
                if failure == "exception":
                    raise OSError("connection lost")
                return {"ErrorCode": 1}
            return {"state": "sent"}

    native = Native({})
    plugin = S10LocoServoPlugin(native, ros2=object())
    closed = []
    monkeypatch.setattr("loco_servo.CoreSubscriber",
                        lambda *_args: SimpleNamespace(_process=SimpleNamespace(is_alive=lambda: True), stop=lambda: closed.append(True)))
    result = plugin.dispatch("start", {"input_topic": "/policy/velocity", "dry_run": False, "confirm": True})
    assert result["state"] == "error"
    assert "导航" in result["message"]
    assert plugin.dispatch("info", {})["state"] == "idle"
    assert plugin._sink is None
    assert plugin._subscriber is None and closed == [True]
    packets = [call[0][2] for call in native.calls]
    writes = [{"Mode": 1}] if failed_command == 0x00500002 else [{"Mode": 1}, {"GaitParam": 0x3002}]
    restored = [{"Mode": 0}] if failed_command == 0x00500002 else [{"GaitParam": 0x1001}, {"Mode": 0}]
    assert packets[:len(writes)] == writes
    assert not any(packets[len(writes)].values())
    assert packets[len(writes) + 1:] == restored


def test_loco_servo_start_respects_explicitly_saved_live_configuration(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    from loco_servo import S10LocoServoPlugin

    class Process:
        def is_alive(self):
            return True

    class Subscriber:
        def __init__(self, *_args):
            self._process = Process()

        def latest(self):
            return None

        def stop(self):
            pass

    monkeypatch.setattr("loco_servo.CoreSubscriber", lambda *_args: Subscriber())
    plugin = S10LocoServoPlugin(FakeNative({}), ros2=object())
    try:
        tool_schema = plugin.get_tool()["inputSchema"]
        assert "dry_run" in tool_schema["x-action-params"]["start"]["params"]
        assert "default" not in tool_schema["properties"]["dry_run"]
        assert plugin.dispatch("config", {"dry_run": False, "confirm": True})["ok"]
        started = plugin.dispatch("start", {"input_topic": "/policy/velocity", "confirm": True})
        assert started["state"] == "ready"
        assert plugin.dispatch("info", {})["dry_run"] is False
    finally:
        plugin.stop()


@pytest.mark.parametrize("state,age,expected", [
    (1, 0.1, ""), (17, 0.1, ""), (4, 0.1, "不是站立"),
    (1, 2.0, "已过期"), (None, 0.1, "没有可用的 MotionState"),
])
def test_s10_motion_posture_gate_requires_fresh_standing_state(monkeypatch, state, age, expected):
    device = _load_device(monkeypatch)
    nodes = SimpleNamespace(
        _motion_lock=threading.Lock(), motion_state=state,
        motion_received_at=time.monotonic() - age,
    )
    plugin = device.S10MotionPlugin(FakeNative({}), nodes)

    assert expected in plugin.standing_problem()


def test_loco_servo_holds_and_refuses_velocity_when_robot_is_not_standing(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    from loco_servo import S10LocoServoPlugin

    native = FakeNative({})
    motion = SimpleNamespace(standing_problem=lambda: "机器人当前 MotionState=4")
    plugin = S10LocoServoPlugin(native, ros2=object(), motion=motion)
    plugin._dry_run = False

    plugin._apply((0.5, 0.0, 0.0, 0.0, 0.0, 0.2))

    assert plugin._refused == 1
    assert plugin._applied == 0
    assert len(native.calls) == 1
    assert native.calls[0][0][2] == {
        "X": 0.0, "Y": 0.0, "Z": 0.0,
        "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0,
    }


def test_loco_servo_rechecks_motion_permission_after_environment_revocation(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    from loco_servo import S10LocoServoPlugin

    plugin = S10LocoServoPlugin(FakeNative({}), ros2=object())
    configured = plugin.dispatch("config", {"dry_run": False, "confirm": True})
    assert configured["ok"] and configured["dry_run"] is False

    monkeypatch.setenv("S10_MOTION_ENABLED", "0")
    denied_config = plugin.dispatch("config", {"dry_run": False, "confirm": True})
    assert denied_config["code"] == "MOTION_DISABLED"
    denied_start = plugin.dispatch("start", {
        "input_topic": "/policy/velocity",
    })
    assert denied_start["state"] == "error"
    assert "S10_MOTION_ENABLED" in denied_start["message"]
    assert plugin.dispatch("info", {})["motion_enabled"] is False


def test_loco_servo_rejects_invalid_motion_permission(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_MOTION_ENABLED", "true")
    from loco_servo import S10LocoServoPlugin

    plugin = S10LocoServoPlugin(FakeNative({}), ros2=object())
    result = plugin.dispatch("config", {"dry_run": False, "confirm": True})
    assert result["code"] == "INVALID_MOTION_PERMISSION"


def test_loco_servo_holds_if_core_subscriber_dies(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    from loco_servo import S10LocoServoPlugin

    class Process:
        alive = True

        def is_alive(self):
            return self.alive

    class Subscriber:
        def __init__(self, *_args):
            self._process = Process()

        def latest(self):
            return None

        def stop(self):
            pass

    subscriber = Subscriber()
    monkeypatch.setattr("loco_servo.CoreSubscriber", lambda *_args: subscriber)
    native = FakeNative({})
    plugin = S10LocoServoPlugin(native, ros2=object())
    try:
        assert plugin.dispatch("config", {"dry_run": False, "confirm": True})["ok"]
        assert plugin.dispatch("start", {"input_topic": "/policy/velocity", "confirm": True})["state"] == "ready"
        plugin._apply([0.2, 0.0, 0.0, 0.0, 0.0, 0.1])
        assert native.calls[-1][0][2]["X"] == 0.2

        subscriber._process.alive = False
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and plugin.dispatch("info", {})["state"] != "paused":
            time.sleep(0.01)

        assert plugin.dispatch("info", {})["state"] == "paused"
        assert native.calls[-1][0][2] == {
            "X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0,
        }
    finally:
        plugin.stop()


def test_loco_servo_core_stream_validates_messages_and_watchdog_holds(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    from loco_servo import S10LocoServoPlugin

    class Process:
        def is_alive(self):
            return True

    class Subscriber:
        def __init__(self, *_args):
            self._process = Process()
            self.payloads = []

        def latest(self):
            return self.payloads.pop(0) if self.payloads else None

        def stop(self):
            pass

    def command(values, *, stamp_ms=None, ttl_ms=500, seq=1):
        stamp_ms = max(int(time.time() * 1000), plugin._barrier_ms + 1) if stamp_ms is None else stamp_ms
        return json.dumps({
            "schema": "motus.control/1", "seq": seq, "stamp_ms": stamp_ms,
            "obs_stamp_ms": stamp_ms, "ttl_ms": ttl_ms, "source": "test",
            "priority": 50, "mode": "twist", "dof": 6, "values": values,
        })

    def wait_for(predicate):
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        pytest.fail("timed out waiting for loco_servo reader")

    subscriber = Subscriber()
    monkeypatch.setattr("loco_servo.CoreSubscriber", lambda *_args: subscriber)
    native = FakeNative({})
    plugin = S10LocoServoPlugin(native, ros2=object())
    try:
        plugin.dispatch("config", {"dry_run": False, "confirm": True})
        assert plugin.dispatch("start", {"input_topic": "/policy/velocity", "confirm": True})["state"] == "ready"
        native.calls.clear()  # Count velocity/watchdog sends after navigation setup.

        subscriber.payloads.append(command([0.2, 0.0, 0.0, 0.0, 0.0, -0.2]))
        wait_for(lambda: len(native.calls) == 1)
        assert native.calls[-1][0][2] == {
            "X": .03, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": -0.2,
        }

        time.sleep(0.06)
        subscriber.payloads.append(command([0.1, 0.0, 0.0, 0.0, 0.0, 0.0],
                                           stamp_ms=int(time.time() * 1000) - 1000,
                                           ttl_ms=100, seq=2))
        wait_for(lambda: (plugin._last or {}).get("verdict") == "DROPPED")
        assert len(native.calls) == 1

        time.sleep(0.06)
        subscriber.payloads.append(command([2.0, 0.0, 0.0, 0.0, 0.0, 0.0], seq=3))
        wait_for(lambda: (plugin._last or {}).get("verdict") == "CLAMPED")
        assert len(native.calls) == 2
        assert native.calls[-1][0][2]["X"] == pytest.approx(.06)

        time.sleep(0.06)
        subscriber.payloads.append(command([0.1, 0.0, 0.2, 0.0, 0.0, 0.0], seq=4))
        wait_for(lambda: (plugin._last or {}).get("verdict") == "REJECTED")
        assert len(native.calls) == 2

        refused = plugin.dispatch("info", {})["refused"]
        subscriber.payloads.append("not-json")
        wait_for(lambda: plugin.dispatch("info", {})["refused"] == refused + 1)
        assert len(native.calls) == 2

        wait_for(lambda: len(native.calls) == 3)
        assert native.calls[-1][0][2] == {
            "X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0,
        }
    finally:
        plugin.stop()


@pytest.mark.parametrize("failure", [RuntimeError("send failed"), {"ErrorCode": 7}])
def test_loco_servo_native_send_failure_holds_and_disarms(monkeypatch, failure):
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_MOTION_ENABLED", "1")
    from loco_servo import S10LocoServoPlugin

    class Native(FakeNative):
        def send(self, *args, **kwargs):
            self.calls.append((args, kwargs))
            if len(self.calls) == 1:
                return failure if not isinstance(failure, Exception) else (_ for _ in ()).throw(failure)
            return {"state": "held"}

    plugin = S10LocoServoPlugin(Native({}), ros2=object())
    plugin._dry_run = False
    plugin._running = True
    plugin._sink = SimpleNamespace(rebase=lambda values: None)
    with pytest.raises((RuntimeError, Exception)):
        plugin._apply([0.2, 0, 0, 0, 0, 0.1])
    assert plugin._running is False
    assert plugin._paused is True
    assert plugin._sink is None
    assert plugin.native.calls[-1][0][2]["X"] == 0.0


def test_control_schema_exposes_supported_navigation_and_light_options(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    nav_params = device.S10NavigationPlugin(native).get_tool()["inputSchema"]["x-action-params"]["goal"]["params"]
    localize_params = device.S10NavigationPlugin(native).get_tool()["inputSchema"]["x-action-params"]["localize"]["params"]
    light_tool = device.S10SingleLightPlugin(native, "head").get_tool()
    actions = light_tool["inputSchema"]["x-action-params"]
    light_params = actions["constant"]["params"]

    assert set(nav_params) == {"x", "y", "z", "yaw_degrees", "point_type", "gait", "speed", "reverse", "avoid_obstacles", "autonomous", "confirm"}
    assert set(localize_params) == {"x", "y", "z", "yaw_degrees", "confirm"}
    assert set(light_params) == {"color"}
    assert set(actions) == {"constant", "fill_flow", "moving_flow", "gradient_flow", "breathe", "blink"}
    assert "cycle_seconds" not in actions["constant"]["params"]
    assert "cycle_seconds" in actions["breathe"]["params"]
    assert "cycle_seconds" in actions["blink"]["params"]
    assert light_tool["name"] == "head_light"
    charge_schema = device.S10ChargePlugin(native).get_tool()["inputSchema"]
    assert charge_schema["x-is-dangerous"] is True
    assert charge_schema["x-resource"] == "base"
    assert "confirm" in charge_schema["x-action-params"]["start_charging"]["params"]
    assert "confirm" in charge_schema["x-action-params"]["stop_charging"]["params"]


def test_light_uses_named_colors_and_effects_in_native_protocol(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    plugin = device.S10SingleLightPlugin(native, "head")
    plugin.dispatch("breathe", {"color": "绿色", "cycle_seconds": 3})

    assert native.calls[-1][0] == (0x00100005, 0x00200002, {
        "CustomMode": True,
        "Led": [
            {"Type": 4, "Color": [2], "Cycle": 3},
            {"Type": 0, "Color": [1]},
        ],
    })
    assert native.calls[-1][1] == {}


def test_head_and_tail_light_cards_are_independent(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    head = device.S10SingleLightPlugin(native, "head")
    tail = device.S10SingleLightPlugin(native, "tail")
    assert head.get_tool()["name"] == "head_light"
    assert tail.get_tool()["name"] == "tail_light"
    assert "cycle_seconds" not in head.get_tool()["inputSchema"]["x-action-params"]["constant"]["params"]
    head.dispatch("constant", {"color": "白色"})
    tail.dispatch("blink", {"color": "蓝色", "cycle_seconds": 2})
    assert native.calls[-2][0][2]["Led"][0] == {"Type": 0, "Color": [1]}
    assert native.calls[-1][0][2]["Led"][1] == {"Type": 5, "Color": [3], "Cycle": 2}
    assert len(native.calls[-1][0][2]["Led"]) == 2


def test_light_uses_fire_and_forget_when_firmware_has_no_response(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    result = device.S10SingleLightPlugin(native, "head").dispatch("constant", {})
    assert result["state"] == "sent"
    assert native.calls[-1][0][:2] == (0x00100005, 0x00200002)


def test_single_light_gradient_sends_selected_color(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    device.S10SingleLightPlugin(native, "head").dispatch("gradient_flow", {"color": "绿色"})
    leds = native.calls[-1][0][2]["Led"]
    assert leds[0] == {"Type": device.LIGHT_EFFECTS["渐变流水"],
                       "Color": [device.LIGHT_COLORS["绿色"]]}
    assert len(leds) == 2


def test_light_constant_effect_omits_cycle_from_native_payload(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    device.S10SingleLightPlugin(native, "head").dispatch("constant", {"color": "白色"})
    leds = native.calls[-1][0][2]["Led"]
    assert "Cycle" not in leds[0]
    assert "Cycle" not in leds[1]


def test_light_blink_action_sets_independent_cycles_for_lamps(monkeypatch):
    device = _load_device(monkeypatch)
    native = FakeNative({})
    device.S10SingleLightPlugin(native, "head").dispatch("blink", {
        "color": "绿色", "cycle_seconds": 4})
    leds = native.calls[-1][0][2]["Led"]
    assert leds[0]["Type"] == device.LIGHT_EFFECTS["闪烁"]
    assert leds[0]["Cycle"] == 4
    assert leds[0]["Color"] == [device.LIGHT_COLORS["绿色"]]
    assert leds[1]["Type"] == device.LIGHT_EFFECTS["常亮"]


def test_lidar_source_locks_to_first_valid_configured_stream(monkeypatch):
    device = _load_device(monkeypatch)
    nodes = object.__new__(device.S10Nodes)
    nodes._lidar_topics = ["/DEPTH_POINTS", "/local_scans", "/LIDAR/POINTS"]
    nodes._active_lidar_source = None
    nodes._lidar_source_last_seen = {}
    nodes._lidar_topic_stats = {}
    nodes.front_depth_input = None
    nodes._lidar_source_lock = threading.Lock()
    nodes._stream_lock = threading.Lock()
    nodes._stream_stats = {"lidar_cloud": {"received": 0, "published": 0, "dropped": 0,
                                      "last_received": None, "last_published": None}}
    nodes._source_topics = {"lidar_cloud": list(nodes._lidar_topics)}
    nodes.media_workers = SimpleNamespace(submit=lambda *_args: True)
    msg = SimpleNamespace(fields=[], is_bigendian=False, width=0, height=0,
                          row_step=0, point_step=0, data=b"",
                          header=SimpleNamespace(
                              stamp=SimpleNamespace(sec=1, nanosec=0), frame_id="aos_lidar"))
    nodes._forward_lidar("/DEPTH_POINTS", msg)
    assert nodes._active_lidar_source == "/DEPTH_POINTS"
    assert nodes._stream_stats["lidar_cloud"]["received"] == 1
    assert nodes._stream_stats["lidar_cloud"]["dropped"] == 0
    nodes._forward_lidar("/local_scans", msg)
    assert nodes._active_lidar_source == "/DEPTH_POINTS"
    assert nodes._stream_stats["lidar_cloud"]["received"] == 1


def test_lidar_source_fails_over_after_active_source_stales(monkeypatch):
    device = _load_device(monkeypatch)
    nodes = object.__new__(device.S10Nodes)
    nodes._lidar_topics = ["/ALIGNED_POINTS", "/DEPTH_POINTS", "/local_scans", "/LIDAR/POINTS"]
    nodes._active_lidar_source = "/ALIGNED_POINTS"
    nodes._lidar_source_last_seen = {"/ALIGNED_POINTS": time.monotonic() - 1.0}
    nodes._lidar_topic_stats = {}
    nodes.front_depth_input = None
    nodes._lidar_source_lock = threading.Lock()
    nodes._stream_lock = threading.Lock()
    nodes._stream_stats = {"lidar_cloud": {"received": 0, "published": 0, "dropped": 0,
                                            "last_received": None, "last_published": None}}
    nodes._source_topics = {"lidar_cloud": list(nodes._lidar_topics)}
    nodes.media_workers = SimpleNamespace(submit=lambda *_args: True)
    msg = SimpleNamespace(fields=[], is_bigendian=False, width=0, height=0,
                          row_step=0, point_step=0, data=b"")
    nodes._forward_lidar("/local_scans", msg)
    assert nodes._active_lidar_source == "/local_scans"
    assert nodes._stream_stats["lidar_cloud"]["received"] == 1
    nodes._forward_lidar("/ALIGNED_POINTS", msg)
    assert nodes._active_lidar_source == "/ALIGNED_POINTS"
    assert nodes._stream_stats["lidar_cloud"]["received"] == 2


def test_lidar_preferred_source_immediately_reclaims_stream_after_failover(monkeypatch):
    device = _load_device(monkeypatch)
    nodes = object.__new__(device.S10Nodes)
    nodes._lidar_topics = ["/ALIGNED_POINTS", "/FULL_CLOUD_MAP", "/DEPTH_POINTS"]
    nodes._active_lidar_source = "/FULL_CLOUD_MAP"
    nodes._lidar_source_last_seen = {"/FULL_CLOUD_MAP": time.monotonic()}
    nodes._lidar_topic_stats = {}
    nodes.front_depth_input = None
    nodes._lidar_source_lock = threading.Lock()
    nodes._stream_lock = threading.Lock()
    nodes._stream_stats = {"lidar_cloud": {"received": 0, "published": 0, "dropped": 0,
                                             "last_received": None, "last_published": None}}
    nodes._source_topics = {"lidar_cloud": list(nodes._lidar_topics)}
    accepted = []
    nodes.media_workers = SimpleNamespace(
        submit=lambda lane, job: accepted.append((lane, job)) or True)
    msg = SimpleNamespace(fields=[], is_bigendian=False, width=0, height=0,
                          row_step=0, point_step=0, data=b"")

    nodes._forward_lidar("/ALIGNED_POINTS", msg)

    assert nodes._active_lidar_source == "/ALIGNED_POINTS"
    assert nodes._stream_stats["lidar_cloud"]["received"] == 1
    assert len(accepted) == 1


def test_loco_completion_is_delivered_asynchronously(monkeypatch):
    device = _load_device(monkeypatch)
    completed = threading.Event()
    callback = {}

    def fake_callback(action_id, status, result, tool_name):
        callback.update(action_id=action_id, status=status, result=result, tool=tool_name)
        completed.set()

    monkeypatch.setattr(device, "_post_acp_callback", fake_callback)
    plugin = device.S10MotionPlugin(FakeNative({}))
    plugin._finish({"action_id": "s10-test"}, "completed", {"state": "completed"})
    assert completed.wait(1)
    assert callback["action_id"] == "s10-test"
    assert callback["status"] == "completed"
    assert callback["tool"] == "loco"


def test_acp_callback_posts_standard_terminal_envelope(monkeypatch):
    device = _load_device(monkeypatch)
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:15678")
    requests = []

    class Response:
        status = 204
        def __enter__(self): return self
        def __exit__(self, *_args): pass

    def urlopen(request, **kwargs):
        requests.append((request, kwargs))
        return Response()

    monkeypatch.setattr(device.urllib.request, "urlopen", urlopen)
    device._post_acp_callback("s10_action_123", "cancelled", {"reason": "stopped"}, "loco")

    request, kwargs = requests[0]
    payload = json.loads(request.data)
    assert request.full_url == "https://localhost:15678/api/acp/complete"
    assert request.method == "POST"
    assert payload["action_id"] == "s10_action_123"
    assert payload["status"] == "cancelled"
    assert payload["result"] == {"reason": "stopped"}
    assert payload["tool"] == "loco"
    assert isinstance(payload["ts"], (int, float))
    assert kwargs["timeout"] == 3


def test_malformed_final_fragment_is_discarded_without_killing_decoder():
    decoder = StreamDecoder()
    first = b"{" + b" " * (MAX_ASDU - 1)
    second = b"not-json"
    frame1 = HEADER.pack(SYNC, len(first), 9, 1, 0, 1) + first
    frame2 = HEADER.pack(SYNC, len(second), 9, 1, 1, 1) + second

    assert decoder.feed(frame1) == []
    assert decoder.feed(frame2) == []
    assert 9 not in decoder.fragments


def test_basic_server_uses_tcp_for_request_response(monkeypatch):
    class FakeSocket:
        def __init__(self):
            self.ready = threading.Event()
            self.response = None
            self.closed = False

        def settimeout(self, _timeout):
            pass

        def getpeercert(self, binary_form=False):
            assert binary_form is True
            return b"approved S10 certificate"

        def sendall(self, frame):
            message_id, request = decode_frame(frame)
            body = request["PatrolDevice"]
            self.response = encode_frame(message_id, body["Type"], body["Command"], {"ErrorCode": 0})
            self.ready.set()

        def recv(self, _size):
            assert self.ready.wait(1)
            if self.response is not None:
                response, self.response = self.response, None
                return response
            return b"" if self.closed else self.recv_wait()

        def recv_wait(self):
            while not self.closed:
                time.sleep(0.001)
            return b""

        def close(self):
            self.closed = True
            self.ready.set()

    fake_socket = FakeSocket()
    tls_context = SimpleNamespace(load_cert_chain=lambda cert, key: (
        cert == "/vendor/client.crt" and key == "/vendor/client.key"),
        wrap_socket=lambda sock, server_hostname: (
        sock if server_hostname == "server.local" else pytest.fail("wrong TLS server name")))
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.ssl.SSLContext",
                        lambda _protocol: tls_context)
    monkeypatch.setattr(
        "deep_robotics.s10_pro.basic_server.socket.create_connection",
        lambda address, timeout: fake_socket,
    )
    client = BasicServerClient({"basic_server": {
        "host": "127.0.0.1", "transport": "tls", "tls_tcp_port": 30003, "timeout": 1,
        "tls_client_cert": "/vendor/client.crt", "tls_client_key": "/vendor/client.key",
        "tls_sha256_fingerprint": hashlib.sha256(b"approved S10 certificate").hexdigest(),
    }})
    try:
        response = client.request(0x00100064, 0x00000005)
        assert response["PatrolDevice"]["Items"] == {"ErrorCode": 0}
        assert client.snapshot()["transport"] == "TLS"
        assert client.snapshot()["reports"]["1048676:5"] == response
    finally:
        client.close()


def test_plaintext_gate_runs_aos_script_and_switches_client_to_tcp(monkeypatch):
    client = BasicServerClient({"basic_server": {
        "host": "10.21.33.103", "transport": "tls", "tcp_port": 30003,
        "tls_tcp_port": 30003,
    }})
    client.ssh_password = "robot-password"
    calls = []
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.shutil.which", lambda _name: "/usr/bin/ssh")

    def run(command, **kwargs):
        calls.append((command, kwargs))
        return SimpleNamespace(returncode=0, stdout="加密已关闭，无需重启\n", stderr="")

    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.subprocess.run", run)

    assert client.ensure_plaintext_transport() == {
        "state": "ready", "transport": "TCP", "cached": False,
    }
    assert client.transport == "tcp"
    assert client.port == 30003
    assert calls[0][0][:3] == ["sshpass", "-e", "ssh"]
    assert "sudo -S -p '' bash -c" in calls[0][0][-1]
    assert "systemd-detect-virt --container" in calls[0][0][-1]
    assert calls[0][1]["input"] == "robot-password\n"
    assert client.ensure_plaintext_transport()["cached"] is True
    assert len(calls) == 1


def test_plaintext_gate_reports_reboot_requirement_and_fails_closed(monkeypatch):
    client = BasicServerClient({"basic_server": {
        "host": "10.21.33.103", "transport": "tcp", "tcp_port": 30003,
    }})
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.shutil.which", lambda _name: "/usr/bin/ssh")
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.subprocess.run", lambda *_a, **_k:
                       SimpleNamespace(returncode=1, stdout="", stderr=
                           "配置已保存，重启服务失败，请重启机器狗使配置生效"))

    with pytest.raises(RuntimeError, match="请重启机器狗"):
        client.ensure_plaintext_transport()


def test_plaintext_gate_treats_script_reboot_message_as_failure_even_on_zero_exit(monkeypatch):
    client = BasicServerClient({"basic_server": {
        "host": "10.21.33.103", "transport": "tcp", "tcp_port": 30003,
    }})
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.shutil.which", lambda _name: "/usr/bin/ssh")
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.subprocess.run", lambda *_a, **_k:
                       SimpleNamespace(returncode=0,
                           stdout="配置已保存，请重启机器狗使配置生效。", stderr=""))

    with pytest.raises(RuntimeError, match="请重启机器狗"):
        client.ensure_plaintext_transport()


def test_basic_server_matches_string_encoded_response_type_and_command(monkeypatch):
    class FakeSocket:
        def __init__(self):
            self.ready = threading.Event()
            self.response = None
            self.closed = False

        def settimeout(self, _timeout):
            pass

        def getpeercert(self, binary_form=False):
            assert binary_form is True
            return b"approved S10 certificate"

        def sendall(self, frame):
            _message_id, _request = decode_frame(frame)
            message_id = HEADER.unpack_from(frame)[2]
            payload = b'{"PatrolDevice":{"Type":"0X0010 0064","Command":"0X0000 0005","Items":{"ErrorCode":0}}}'
            self.response = HEADER.pack(SYNC, len(payload), message_id, 1, 0, 1) + payload
            self.ready.set()

        def recv(self, _size):
            assert self.ready.wait(1)
            if self.response is not None:
                response, self.response = self.response, None
                return response
            while not self.closed:
                time.sleep(0.001)
            return b""

        def close(self):
            self.closed = True
            self.ready.set()

    fake_socket = FakeSocket()
    tls_context = SimpleNamespace(load_cert_chain=lambda cert, key: None,
                                  wrap_socket=lambda sock, server_hostname: sock)
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.ssl.SSLContext",
                        lambda _protocol: tls_context)
    monkeypatch.setattr(
        "deep_robotics.s10_pro.basic_server.socket.create_connection",
        lambda address, timeout: fake_socket,
    )
    client = BasicServerClient({"basic_server": {
        "host": "127.0.0.1", "tls_tcp_port": 30003, "timeout": 1,
        "tls_client_cert": "/vendor/client.crt", "tls_client_key": "/vendor/client.key",
        "tls_sha256_fingerprint": hashlib.sha256(b"approved S10 certificate").hexdigest(),
    }})
    try:
        response = client.request(1048676, 5)
        assert response["PatrolDevice"]["Items"]["ErrorCode"] == 0
        assert client.snapshot()["last_error"] is None
        assert "1048676:5" in client.snapshot()["reports"]
    finally:
        client.close()


def test_basic_server_rejects_unpinned_tls_certificate(monkeypatch):
    class FakeSocket:
        def close(self):
            self.closed = True

        def getpeercert(self, binary_form=False):
            return b"unexpected certificate"

    raw_socket = FakeSocket()
    wrapped_socket = FakeSocket()
    context = SimpleNamespace(load_cert_chain=lambda cert, key: None,
                              wrap_socket=lambda _sock, server_hostname: wrapped_socket)
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.ssl.SSLContext",
                        lambda _protocol: context)
    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.socket.create_connection",
                        lambda *_args, **_kwargs: raw_socket)
    client = BasicServerClient({"basic_server": {
        "host": "127.0.0.1", "tls_sha256_fingerprint": "0" * 64,
        "tls_client_cert": "/vendor/client.crt", "tls_client_key": "/vendor/client.key",
    }})
    with pytest.raises(ssl.SSLCertVerificationError, match="pin mismatch"):
        client._connect()
    assert wrapped_socket.closed is True


def test_basic_server_requires_vendor_mtls_identity_before_connect(monkeypatch):
    connect_called = False

    def connect(*_args, **_kwargs):
        nonlocal connect_called
        connect_called = True
        raise AssertionError("must fail before opening a socket")

    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.socket.create_connection", connect)
    client = BasicServerClient({"basic_server": {"host": "127.0.0.1", "transport": "tls"}})
    with pytest.raises(RuntimeError, match="vendor-issued TLS client certificate"):
        client._connect()
    assert connect_called is False


def test_basic_server_can_use_explicit_plain_tcp(monkeypatch):
    class FakeSocket:
        def settimeout(self, _timeout):
            pass

    monkeypatch.setattr("deep_robotics.s10_pro.basic_server.socket.create_connection",
                        lambda address, timeout: (address == ("127.0.0.1", 30003) and FakeSocket()))
    client = BasicServerClient({"basic_server": {
        "host": "127.0.0.1", "transport": "tcp", "tcp_port": 30003,
    }})
    client._connect()
    assert client._socket is not None


def test_basic_server_requires_client_certificate_and_key_as_a_pair():
    with pytest.raises(ValueError, match="requires both client certificate and private key"):
        BasicServerClient({"basic_server": {"tls_client_cert": "/tmp/client.crt"}})


def test_basic_server_rejects_malformed_tls_fingerprint():
    with pytest.raises(ValueError, match="64 hex digits"):
        BasicServerClient({"basic_server": {"tls_sha256_fingerprint": "z" * 64}})


def test_basic_server_default_pin_matches_verified_robot_certificate():
    expected = "6C:D4:11:BF:AF:FE:D2:C5:D9:3F:80:D3:0E:DB:51:4E:6B:19:4E:F2:E3:3A:19:9A:85:1B:BF:F9:CE:50:B4:15"
    assert DEFAULT_TLS_SHA256_FINGERPRINT == expected.replace(":", "").lower()
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    assert config["basic_server"]["tls_sha256_fingerprint"] == DEFAULT_TLS_SHA256_FINGERPRINT
    service = yaml.safe_load((DRIVER / "deploy" / "service.yml").read_text())
    environment = service["deep-robotics-s10-pro"]["environment"]
    assert f"S10_BASIC_SERVER_TLS_SHA256=${{S10_BASIC_SERVER_TLS_SHA256:-{DEFAULT_TLS_SHA256_FINGERPRINT}}}" in environment
