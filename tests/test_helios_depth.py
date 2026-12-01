import json
import math
import socket
import struct
import sys
import threading
import time
import zlib
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from rokae.helios.depth_socket import HEADER, open_depth_server, read_depth_frame
from rokae.helios.depth import DepthSensorCard, _DepthStream
from rokae.helios.orbbec import HEIGHT, WIDTH, encode_depth

REPO = Path(__file__).resolve().parents[1]
DRIVER = REPO / "rokae/helios"


def test_depth_ships_with_existing_helios_cards_and_service():
    descriptor = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
    assert descriptor["id"] == "rokae-helios-driver"
    assert descriptor["port"] == 15747
    assert {card["name"]: card["type"] for card in descriptor["cards"]} == {
        "joints": "sensor", "battery": "sensor", "camera_rgb": "sensor",
        "camera_depth": "sensor", "model": "resource",
    }

    template = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))
    assert list(template) == ["rokae-helios"]
    svc = template["rokae-helios"]
    assert svc["container_name"] == "embodied-rokae-helios"
    assert "/run/motus-helios-depth-driver:/run/helios-depth:ro" in svc["volumes"]


def test_depth_encodes_millimetres_and_preserves_invalid_pixels():
    native = struct.pack("<4H", 0, 2000, 65535, 10) * (WIDTH * HEIGHT // 4)
    assert zlib.decompress(encode_depth(native, 1)) == native
    assert zlib.decompress(encode_depth(native, 0.5))[:8] == struct.pack("<4H", 0, 1000, 32768, 5)


def test_depth_socket_reads_fragmented_header_metadata_and_frame():
    captured = time.monotonic()
    metadata = json.dumps({"captured_monotonic": captured, "K": [1.0]}).encode()
    payload = b"depth frame"
    header = HEADER.pack(123, len(metadata), len(payload))
    receiver, sender = socket.socketpair()
    chunks = (header[:3], header[3:], metadata[:5], metadata[5:], payload[:4], payload[4:])

    def send_frame():
        for chunk in chunks:
            sender.sendall(chunk)
            time.sleep(.005)

    with receiver, sender:
        worker = threading.Thread(target=send_frame)
        worker.start()
        try:
            assert read_depth_frame(receiver) == ("frame", captured, 123, payload, [1.0])
        finally:
            worker.join(timeout=1)


def test_depth_socket_reports_eof_with_partial_frame():
    receiver, sender = socket.socketpair()
    with receiver, sender:
        sender.sendall(HEADER.pack(123, 2, 4) + b"{}xx")
        sender.shutdown(socket.SHUT_WR)
        with pytest.raises(OSError, match="disconnected"):
            read_depth_frame(receiver)


@pytest.mark.skipif(sys.platform != "linux", reason="The host depth source runs on Linux")
def test_depth_socket_recovers_stale_path_and_keeps_live_socket(tmp_path):
    path = tmp_path / "depth.sock"
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as old:
        old.bind(str(path))
    assert path.is_socket()

    with open_depth_server(path):
        assert path.is_socket()
        inode = path.stat().st_ino
        with pytest.raises(OSError, match="socket path is in use"):
            with open_depth_server(path):
                pytest.fail("an existing live socket was replaced")
        assert path.stat().st_ino == inode
    assert not path.exists()

    path.write_text("keep this file", encoding="utf-8")
    with pytest.raises(FileExistsError, match="non-socket"):
        with open_depth_server(path):
            pytest.fail("an existing regular file was replaced")
    assert path.read_text(encoding="utf-8") == "keep this file"


@pytest.mark.parametrize("bad_layout", [True, False], ids=["short-frame", "invalid-scale"])
def test_depth_rejects_invalid_frames(bad_layout):
    raw = b"short" if bad_layout else bytes(WIDTH * HEIGHT * 2)
    scale = 1.0 if bad_layout else float("nan")
    with pytest.raises(ValueError):
        encode_depth(raw, scale)


def test_depth_saves_configuration_and_reports_missing_host_socket_on_start(tmp_path):
    camera = object.__new__(_DepthStream)
    camera.depth_socket = tmp_path / "missing.sock"
    camera.topic = {"topic": "/rokae_helios/camera/depth/visual_depth", "format": "image/depth-zlib"}
    card = DepthSensorCard(camera, None)
    args = {"instance_id": "test-card"}
    assert card.dispatch("config", {**args, "position": "head"}) == {
        "state": "configured", "position": "head", "topic_out": [camera.topic],
    }
    with pytest.raises(ValueError, match="host depth socket is missing"):
        card.dispatch("start", args)
    assert not card.active_positions


def test_depth_card_publishes_independent_head_and_chest_frames(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(
        CompressedImage=lambda: SimpleNamespace(header=SimpleNamespace())))
    monkeypatch.setattr(Path, "is_socket", lambda path: path.parent == Path("/host"))
    messages = {}

    def create_publisher(_message_type, topic, _qos):
        messages[topic] = []
        return SimpleNamespace(publish=messages[topic].append)

    node = SimpleNamespace(create_publisher=create_publisher, get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: object())))
    head_topic = "/rokae_helios/camera/depth/visual_depth"
    chest_topic = "/rokae_helios/camera/chest/depth/visual_depth"
    head = _DepthStream(node, head_topic, "head-frame",
                        "/host/head.sock", "head-camera")
    chest = _DepthStream(node, chest_topic, "chest-frame",
                         "/host/chest.sock", "chest-camera")

    def start(stream):
        stream.stop_capture.clear()
        stream.thread = object()

    for stream in (head, chest):
        monkeypatch.setattr(stream, "start", lambda stream=stream: start(stream))
    card = DepthSensorCard(head, chest)
    definition = card.get_tool()
    assert definition["name"] == "camera_depth" and definition["type"] == "sensor"
    assert definition["multiInstance"]
    assert definition["topic_out"] == [{"format": "image/depth-zlib"}]
    assert {name: action["params"] for name, action in definition["inputSchema"]["x-action-params"].items()} == {
        "config": ["position"], "start": [], "stop": [], "info": [],
    }
    position_schema = definition["configSchema"]["properties"]["position"]
    assert position_schema["scope"] == "instance"
    assert [choice["const"] for choice in position_schema["oneOf"]] == ["head", "chest"]
    card.start()
    assert card.dispatch("info", {})["topic_out"] == [head.topic, chest.topic]
    assert head.thread is chest.thread is None
    chest_args = {"instance_id": "chest-card"}
    head_args = {"instance_id": "head-card"}
    assert card.dispatch("info", head_args)["state"] == "unconfigured"
    with pytest.raises(ValueError, match="select a camera"):
        card.dispatch("start", head_args)
    with pytest.raises(ValueError, match="position must"):
        card.dispatch("config", {**head_args, "position": "rear"})
    assert card.dispatch("config", {**head_args, "position": "head"})["topic_out"] == [head.topic]
    assert card.dispatch("config", {**chest_args, "position": "chest"})["topic_out"] == [chest.topic]
    assert head.thread is chest.thread is None
    assert card.dispatch("start", head_args)["topic_out"] == [head.topic]
    assert card.dispatch("start", chest_args)["topic_out"] == [chest.topic]
    assert card.dispatch("config", {**head_args, "position": "chest"})["state"] == "configured"
    with pytest.raises(ValueError, match="already in use"):
        card.dispatch("start", head_args)
    assert card.dispatch("info", head_args)["position"] == "head"

    pixels = {head_topic: b"\x00\x07", chest_topic: b"\x00\x09"}
    for stream, focal in ((head, 450.0), (chest, 420.0)):
        topic = stream.topic["topic"]
        raw = pixels[topic] * (WIDTH * HEIGHT)
        stream.publish_frame(time.monotonic(), 123, encode_depth(raw, 1.0),
                             [focal, 0.0, 320.0, 0.0, focal, 240.0, 0.0, 0.0, 1.0])
        msg, = messages[topic]
        assert zlib.decompress(msg.data) == raw
        assert msg.header.frame_id == stream.frame_id

    for args, stream, focal in ((head_args, head, 450.0), (chest_args, chest, 420.0)):
        info = card.dispatch("info", args)
        assert info["topic_out"] == [stream.topic]
        assert len(info["camera_info"]) == 1
        assert info["camera_info"][0]["id"] == stream.camera_id
        assert info["camera_info"][0]["K"][0] == focal
        assert info["state"] == "online"

    assert card.dispatch("stop", chest_args) == {"state": "idle"}
    head.publish_frame(time.monotonic(), 124, messages[head_topic][0].data, head.intrinsics)
    assert card.dispatch("read", head_args)["frame_count"] == 2
    assert card.dispatch("info", chest_args)["state"] == "idle"
    assert len(messages[chest_topic]) == 1
    assert card.dispatch("start", chest_args)["topic_out"] == [chest.topic]
    assert not chest.stop_capture.is_set()
    card.dispatch("stop", chest_args)
    assert card.dispatch("start", head_args)["topic_out"] == [chest.topic]
    assert head.stop_capture.is_set()
    card.stop()
    assert head.stop_capture.is_set() and chest.stop_capture.is_set()


def test_depth_stop_interrupts_a_blocked_socket_read(monkeypatch):
    import tempfile
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(CompressedImage=object))
    node = SimpleNamespace(create_publisher=lambda *_: SimpleNamespace(publish=lambda _: None))
    path = Path(tempfile.mkdtemp(dir="/tmp")) / "head.sock"
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
        server.bind(str(path))
        server.listen(1)
        stream = _DepthStream(node, "/t", "frame", path, "camera")
        stream.start()
        peer, _ = server.accept()  # Connected, but the source never sends a frame.
        with peer:
            deadline = time.monotonic() + 1
            while stream.link is None and time.monotonic() < deadline:
                time.sleep(.01)
            stream.stop()
            stream.thread.join(timeout=1)
            assert not stream.thread.is_alive()
    path.unlink()
