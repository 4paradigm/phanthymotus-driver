import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import time

import pytest
import yaml

from common.vendor_runtime import DriverBundle
from rokae.helios.imu import HeliosImu, _ImuStream, rpy
from rokae.helios.imu_orbbec import SDK, XYZ, imu_reader
from rokae.helios.imu_orientation import OrientationFilter


REPO = Path(__file__).resolve().parents[1]
DRIVER = REPO / "rokae/helios"


def test_imu_reader_uses_orbbec_2_9_3_frame_types():
    requested_types = []
    accel_frame, gyro_frame = object(), object()

    def get_frame(_frameset, frame_type):
        requested_types.append(frame_type)
        # OBFrameType in OrbbecSDK v2.9.3 ObTypes.h.
        return {4: accel_frame, 7: gyro_frame}.get(frame_type)

    def accel(frame):
        assert frame is accel_frame
        return XYZ(1.0, 0.0, 9.75)

    def gyro(frame):
        assert frame is gyro_frame
        return XYZ(0.0, 0.0, 0.25)

    functions = {
        "frameset_get_frame": get_frame,
        "frame_get_timestamp_us": lambda _frame: 1234,
        "accel_frame_get_value": accel,
        "gyro_frame_get_value": gyro,
    }
    sdk = SimpleNamespace(bind=lambda name, *_: functions[name], own=lambda *_: None)
    stamp, (acceleration, angular_velocity, orientation) = imu_reader(sdk)(None, object())
    assert requested_types == [4, 7]
    assert stamp == 1234
    assert acceleration == (1.0, 0.0, 9.75)
    assert angular_velocity == (0.0, 0.0, 0.25)
    assert orientation is None


def test_main_driver_descriptor_advertises_imu_with_existing_cards():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    descriptor = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
    assert descriptor["id"] == "rokae-helios-driver"
    assert descriptor["port"] == config["mcp_port"] == 15747
    assert descriptor["mcp_url"] == "http://localhost:15747/mcp"
    assert {card["name"]: card["type"] for card in descriptor["cards"]} == {
        "joints": "sensor", "battery": "sensor", "estop": "sensor", "camera_rgb": "sensor",
        "camera_depth": "sensor", "imu": "sensor", "loco_state": "sensor",
        "base_drive": "actuator", "loco_relative_move": "actuator", "model": "resource", "arm_control": "actuator",
        "waist": "actuator",
        "mic": "sensor", "speaker": "actuator",
        "vision_capture": "actuator",
        "point2point_teach": "actuator", "trajectory_teach": "actuator", "home": "actuator",
        "controlled_spatial": "actuator", "controlled_spatial_map": "sensor",
    }


def test_main_service_grants_the_required_camera_nodes_without_per_node_binds():
    services = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))
    assert set(services) == {"rokae-helios"}
    service = services["rokae-helios"]
    assert service["container_name"] == "embodied-rokae-helios"
    assert "/dev:/dev:ro" in service["volumes"]
    assert "/run/udev:/run/udev:ro" in service["volumes"]
    assert "devices" not in service
    # The SDK ships in the image; nothing about it is host- or site-specific.
    assert not any("orbbec" in str(mount).lower() for mount in service["volumes"])
    assert not any("ORBBEC" in entry for entry in service["environment"])


def test_image_pins_the_official_sdk_by_checksum():
    dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
    assert "public/orbbec/OrbbecSDK_v2.9.3_" in dockerfile
    assert "ARG ORBBEC_SDK_SHA256=ce2c476c283b932181b04daf44debadff9e4a743344bd69eecf34f8c18009ac1" in dockerfile
    assert "sha256sum -c" in dockerfile


def test_camera_selection_uses_the_gmsl_link():
    sdk = object.__new__(SDK)
    # Discovery order can vary between boots and units.
    devices = [
        (b"Orbbec Gemini 335Lg", b"gmsl2-2"),
        (b"Gemini 335Lg", b"gmsl2-0"),
        (b"Gemini 336", b"gmsl2-4"),
    ]
    functions = {
        "create_context_with_config": lambda *_: object(),
        "enable_net_device_enumeration": lambda *_: None,
        "query_device_list": lambda *_: devices,
        "device_list_get_count": len,
        "device_list_get_device_name": lambda items, index: items[index][0],
        "device_list_get_device_uid": lambda items, index: items[index][1],
        "device_list_get_device": lambda items, index: items[index],
    }
    sdk.bind = lambda name, *_: functions[name]
    sdk.own = lambda _stack, value, _release: value
    path = Path("/sdk")
    assert sdk.device(None, path, "gmsl2-0") == devices[1]
    assert sdk.device(None, path, "gmsl2-2") == devices[0]
    with pytest.raises(RuntimeError, match="not a Gemini 335Lg"):
        sdk.device(None, path, "gmsl2-4")
    with pytest.raises(RuntimeError, match="gmsl2-6"):
        sdk.device(None, path, "gmsl2-6")


CONFIG = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))


def test_each_camera_publishes_the_standard_imu_fields_on_its_own_topic():
    published = {}
    card = HeliosImu(CONFIG, "helios", None)
    card.message_type = SimpleNamespace
    card.publishers = {side: SimpleNamespace(publish=lambda msg, side=side: published.__setitem__(
        side, json.loads(msg.data))) for side in ("head", "chest")}
    assert card.topics == [{"topic": "/helios/state/imu/head", "format": "data/json"},
                           {"topic": "/helios/state/imu/chest", "format": "data/json"}]
    head, chest = card.streams["head"], card.streams["chest"]
    for stream in (head, chest):
        stream.thread = object()
    now = time.monotonic()
    head.publish_frame(now, 30, ((1.0, 0.0, 9.8), (0.0, 0.0, 0.1), None))
    chest.publish_frame(now, 44, ((2.0, 0.0, 9.8), (0.0, 0.0, 0.2), (0, 0, 0, 1)))
    card.publish_status()
    assert published["head"] == {
        "quaternion": None, "gyroscope": [0.0, 0.0, 0.1], "accelerometer": [1.0, 0.0, 9.8], "rpy": None,
        "frame_id": "helios_gemini_head_imu_frame", "device_stamp_us": 30, "state": "online", "error": None}
    assert published["chest"]["quaternion"] == [1, 0, 0, 0]
    assert published["chest"]["rpy"] == [0.0, 0.0, 0.0]
    assert published["chest"]["frame_id"] == "helios_gemini_chest_imu_frame"

    head.received -= 2
    card.publish_status()
    assert published["head"]["state"] == "stale" and published["head"]["accelerometer"] is None
    assert published["chest"]["state"] == "online" and published["chest"]["accelerometer"] == [2.0, 0.0, 9.8]
    info = card.dispatch("info", {})
    assert info["name"] == "imu" and info["type"] == "sensor" and info["topic_out"] == card.topics
    assert info["head"]["state"] == "stale"

    assert card.dispatch("stop", {}) == {"state": "idle"}
    assert card.payload()["head"]["state"] == card.payload()["chest"]["state"] == "idle"


def test_rpy_matches_the_quaternion():
    half = math.pi / 8  # 45 degrees about each single axis
    assert rpy((math.sin(half), 0, 0, math.cos(half))) == pytest.approx([math.pi / 4, 0, 0])
    assert rpy((0, math.sin(half), 0, math.cos(half))) == pytest.approx([0, math.pi / 4, 0])
    assert rpy((0, 0, math.sin(half), math.cos(half))) == pytest.approx([0, 0, math.pi / 4])


def test_invalid_or_shared_camera_links_refuse_to_start():
    for cameras in ({"head": {"uid": "gmsl2-0"}, "chest": {"uid": "gmsl2-0"}},
                    {"head": {"uid": "gmsl2-0"}, "chest": {"uid": "../x"}},
                    {"head": {"uid": "gmsl2-0"}}):
        card = HeliosImu({"imu_cameras": cameras}, "helios", None)
        assert card.dispatch("start", {})["state"] == "error"


def test_imu_frame_ids_come_from_config():
    cameras = {
        "head": {"uid": "gmsl2-0", "frame_id": "custom_head_imu"},
        "chest": {"uid": "gmsl2-2", "frame_id": "custom_chest_imu"},
    }
    card = HeliosImu({"imu_cameras": cameras}, "helios", None)
    info = card.dispatch("info", {})
    assert info["head"]["frame_id"] == "custom_head_imu"
    assert info["chest"]["frame_id"] == "custom_chest_imu"

    del cameras["chest"]["frame_id"]
    card = HeliosImu({"imu_cameras": cameras}, "helios", None)
    assert card.dispatch("start", {}) == {
        "state": "error",
        "message": "imu_cameras.chest.frame_id must be a non-empty string",
    }


def test_imu_uses_main_ros_context_and_only_opens_cameras_for_start(monkeypatch, tmp_path):
    context, added, removed, destroyed, captures = object(), [], [], [], []
    messages, callbacks = [], []

    def new_node(name, *, context, start_parameter_services):
        assert name == "helios_camera_imu"
        assert not start_parameter_services
        return SimpleNamespace(
            context=context,
            create_publisher=lambda _type, topic, _qos: SimpleNamespace(
                publish=lambda msg: messages.append(topic)),
            create_timer=lambda period, callback: callbacks.append((period, callback)),
            destroy_node=lambda: destroyed.append(name))

    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=new_node))
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=SimpleNamespace))
    ros = SimpleNamespace(ctx_core=context, executor_core=SimpleNamespace(
        add_node=added.append, remove_node=removed.append))
    card = HeliosImu(CONFIG, "rokae_helios", ros, sdk_dir=str(tmp_path))
    for stream in card.streams.values():
        monkeypatch.setattr(stream, "start", lambda stream=stream: captures.append(stream))
    bundle = DriverBundle([card])

    bundle.start_all()
    assert bundle.dispatch("imu", {"action": "info", "instance_id": "card-123"})["head"]["state"] == "idle"
    assert added == captures == []

    assert bundle.dispatch("imu", {"action": "start"}) == {"state": "running"}
    assert added == [card.node] and card.node.context is context
    assert captures == [card.streams["head"], card.streams["chest"]]
    assert callbacks[0][0] == 0.1
    callbacks[0][1]()
    assert messages == ["/rokae_helios/state/imu/head", "/rokae_helios/state/imu/chest"]
    assert bundle.dispatch("imu", {"action": "stop"}) == {"state": "idle"}
    callbacks[0][1]()
    assert len(messages) == 2
    assert bundle.dispatch("imu", {"action": "start"}) == {"state": "running"}
    assert added == [card.node]

    bundle.stop_all()
    assert removed == added and destroyed == ["helios_camera_imu"]
    assert bundle.dispatch("imu", {"action": "start"})["state"] == "error"


def test_sensor_retries_when_camera_frames_time_out(monkeypatch):
    card = _ImuStream("gmsl2-0", "/sdk", "test-frame")
    card.thread = object()
    card.publish_frame(time.monotonic(), 123, ((0.0, 0.0, 9.8), (0.0, 0.0, 0.0), None))
    attempts, statuses, delays = [], [], []

    def capture():
        attempts.append(card.payload()["state"])
        if len(attempts) == 1:
            raise TimeoutError("no fresh camera frames")
        card.stop_capture.set()

    card.run_capture = capture

    def backoff(seconds):
        delays.append(seconds)
        statuses.append(card.payload())

    monkeypatch.setattr(card.stop_capture, "wait", backoff)

    card.run()

    assert attempts == ["online", "reconnecting"]
    assert delays == [3]
    assert len(statuses) == 1
    assert statuses[0]["state"] == "reconnecting"
    assert statuses[0]["error"] == "no fresh camera frames"
    assert statuses[0]["accelerometer"] is None


def initialize_orientation(fusion, accel=(0, 0, 9.80665)):
    for stamp in range(20_000, 360_001, 20_000):
        result = fusion.update(stamp, accel, (0, 0, 0))
    return result


def test_orientation_aligns_tilt_to_gravity():
    tilt = math.pi / 3
    accel = (0, 9.80665 * math.sin(tilt), 9.80665 * math.cos(tilt))
    fusion = OrientationFilter()

    assert fusion.update(0, accel, (0, 0, 0)) is None
    assert initialize_orientation(fusion, accel) == pytest.approx(
        (math.sin(tilt / 2), 0, 0, math.cos(tilt / 2)))


def test_orientation_integrates_relative_yaw_and_reinitializes_after_gap():
    fusion = OrientationFilter()
    assert initialize_orientation(fusion) == (0, 0, 0, 1)
    for stamp in range(380_000, 1_360_001, 20_000):
        result = fusion.update(stamp, (0, 0, 9.80665), (0, 0, math.pi / 2))
    assert result == pytest.approx((0, 0, math.sqrt(0.5), math.sqrt(0.5)))
    assert fusion.update(1_360_000, (0, 0, 9.80665), (0, 0, 0)) == result
    assert fusion.update(2_000_000, (0, 0, 9.80665), (0, 0, 0)) is None


def test_orientation_rejects_unreliable_gravity_and_corrects_tilt_drift():
    fusion = OrientationFilter()
    for stamp in range(20_000, 360_001, 20_000):
        assert fusion.update(stamp, (0, 0, 25), (0, 0, 0)) is None
    assert fusion.update(380_000, (0, 0, 9.80665), (0, 0, 1)) is None
    for stamp in range(400_000, 760_001, 20_000):
        result = fusion.update(stamp, (0, 0, 9.80665), (0, 0, 0))
    assert result == (0, 0, 0, 1)
    for stamp in range(780_000, 980_001, 20_000):
        result = fusion.update(stamp, (25, 0, 0), (1, 0, 0))
    assert result[0] > 0.1 and result[1:3] == (0, 0)
    for stamp in range(1_000_000, 4_000_001, 20_000):
        result = fusion.update(stamp, (0, 0, 9.80665), (0, 0, 0))
    assert abs(result[0]) < 0.002 and math.hypot(*result) == pytest.approx(1)
