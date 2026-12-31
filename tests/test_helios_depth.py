import json
import math
import shutil
import struct
import subprocess
import sys
import threading
import time
import zlib
from pathlib import Path
from textwrap import indent
from types import SimpleNamespace

import pytest
import yaml

from common.camera_info import parse as parse_camera_info
from rokae.helios import orbbec
from rokae.helios.depth import DepthSensorCard, _DepthStream, create_depth_card
from rokae.helios.orbbec import HEIGHT, WIDTH, encode_depth

REPO = Path(__file__).resolve().parents[1]
DRIVER = REPO / "rokae/helios"


def test_depth_ships_with_existing_helios_cards_and_service():
    descriptor = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
    assert descriptor["id"] == "rokae-helios-driver"
    assert descriptor["port"] == 15747
    assert {"name": "camera_depth", "type": "sensor"} in descriptor["cards"]

    template = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))
    assert list(template) == ["rokae-helios"]
    svc = template["rokae-helios"]
    assert svc["container_name"] == "embodied-rokae-helios"
    assert {mount for mount in svc["volumes"] if isinstance(mount, str)} == {
        "/opt/phanthy-motus/data/helios-arm-teach:/var/lib/helios-teach",
        "/opt/phanthy-motus/data/helios-spatial:/var/lib/helios-spatial",
        "/dev:/dev:ro", "/run/udev:/run/udev:ro",
        "/opt/phanthy-motus/dds-local.xml:/opt/phanthy-motus/dds-local.xml:ro",
        "/opt/phanthy-motus/data/images:/opt/phanthy-motus/data/images:rw",
        # home card: dock registry/traces and the vendor VMR runtime.
        "/opt/phanthy-motus/data/helios_home:/var/lib/helios-home",
        "/opt/phanthy-motus/vendor/vmr-runtime:/opt/vmr-runtime:ro",
    }
    read_only_binds = {mount["target"]: mount for mount in svc["volumes"] if isinstance(mount, dict)}
    assert set(read_only_binds) == {
        "/run/helios-core-ca/cert.pem", "/opt/helios-inex-sdk", "/opt/helios-inex-config", "/opt/helios-spatial-sdk",
    }
    assert all(mount["type"] == "bind" and mount["read_only"] is True
               for mount in read_only_binds.values())
    # The vendor artefacts are optional: a missing bind source must not stop
    # the container, or joints, cameras, depth and odometry go down with the
    # arm. All three are directories, so Docker cannot materialise a missing path as
    # a directory standing where the vendor's own file belongs. The Core
    # certificate stays required -- Agent Core writes it on this same host.
    assert read_only_binds["/opt/helios-inex-sdk"]["bind"]["create_host_path"] is True
    assert read_only_binds["/opt/helios-inex-config"]["bind"]["create_host_path"] is True
    spatial = read_only_binds["/opt/helios-spatial-sdk"]
    assert spatial["source"] == "${HELIOS_VMR_SDK_DIR:-/opt/phanthy-motus/vendor/vmr-runtime/vmr-sdk}"
    assert spatial["bind"]["create_host_path"] is True
    assert read_only_binds["/run/helios-core-ca/cert.pem"]["bind"]["create_host_path"] is False
    assert not svc.get("privileged")


def test_helios_compose_can_disable_arm_motion_without_host_artifacts(tmp_path, monkeypatch):
    standalone = shutil.which("docker-compose")
    compose = [standalone] if standalone else ["docker", "compose"]
    if not shutil.which(compose[0]) or subprocess.run(
        [*compose, "version"], capture_output=True, timeout=10
    ).returncode:
        pytest.skip("Docker Compose is required to resolve the deployment override")

    deploy = DRIVER / "deploy"
    fragment = (deploy / "service.yml").read_text(encoding="utf-8")
    base = "services:\n" + indent(fragment.replace("__IMAGE__", "helios:compose-test"), "  ")
    config = [*compose, "-p", "helios-compose-test", "-f", "-"]

    artifact_targets = {
        "HELIOS_CORE_CA_FILE": "/run/helios-core-ca/cert.pem",
        "HELIOS_INEX_SDK_DIR": "/opt/helios-inex-sdk",
        "HELIOS_INEX_CONFIG_DIR": "/opt/helios-inex-config",
    }
    expected_sources = {}
    for variable, target in artifact_targets.items():
        source = str((tmp_path / variable).resolve())
        monkeypatch.setenv(variable, source)
        expected_sources[target] = source

    def resolve(compose_yaml, *overrides):
        result = subprocess.run(
            [*config, *overrides, "config", "--format", "json"],
            input=compose_yaml, capture_output=True, text=True, timeout=10,
        )
        assert result.returncode == 0, result.stderr
        return json.loads(result.stdout)["services"]["rokae-helios"]

    monkeypatch.delenv("HELIOS_JOINT_MOVE_ENABLED", raising=False)
    monkeypatch.delenv("HELIOS_SPATIAL_NAV_ENABLED", raising=False)
    defaults = resolve(base)
    assert defaults["environment"]["HELIOS_SPATIAL_NAV_ENABLED"] == ""
    assert defaults["environment"]["HELIOS_JOINT_MOVE_ENABLED"] == "1"
    default_sources = {mount["target"]: mount["source"] for mount in defaults["volumes"]}
    assert set(artifact_targets.values()) <= default_sources.keys()
    assert {target: default_sources[target] for target in artifact_targets.values()} == expected_sources

    monkeypatch.setenv("HELIOS_JOINT_MOVE_ENABLED", "1")
    base_without_logging = yaml.safe_load(base)
    del base_without_logging["services"]["rokae-helios"]["logging"]
    disabled = resolve(yaml.safe_dump(base_without_logging), "-f", str(deploy / "compose.no-arm-motion.yml"))
    assert disabled["environment"]["HELIOS_JOINT_MOVE_ENABLED"] == "0"
    # Only the three arm-specific binds are removed. Persistent data stays mounted.
    retained = {mount["target"]: mount["source"] for mount in disabled["volumes"]}
    assert retained == {target: source for target, source in default_sources.items()
                        if target not in artifact_targets.values()}
    assert set(expected_sources.values()).isdisjoint(mount["source"] for mount in disabled["volumes"])
    assert defaults["environment"]["AGENT_CORE_URL"] == "https://127.0.0.1:15678"
    # `check_hostname` is off for Core's SAN-less certificate, so the callback
    # needs no host alias to resolve.
    assert "extra_hosts" not in defaults
    assert disabled["device_cgroup_rules"] == defaults["device_cgroup_rules"]
    assert disabled["logging"] == {"driver": "local", "options": {"max-size": "10m", "max-file": "3"}}


def test_depth_encodes_millimetres_and_preserves_invalid_pixels():
    native = struct.pack("<4H", 0, 2000, 65535, 10) * (WIDTH * HEIGHT // 4)
    assert zlib.decompress(encode_depth(native, 1)) == native
    assert zlib.decompress(encode_depth(native, 0.5))[:8] == struct.pack("<4H", 0, 1000, 32768, 5)
    boundary = struct.pack("<4H", 0, 1, 32767, 32768) * (WIDTH * HEIGHT // 4)
    assert zlib.decompress(encode_depth(boundary, 2))[:8] == struct.pack("<4H", 0, 2, 65534, 0)
    assert zlib.decompress(encode_depth(boundary, 0.5))[:8] == struct.pack("<4H", 0, 0, 16384, 16384)


@pytest.mark.parametrize("bad_layout", [True, False], ids=["short-frame", "invalid-scale"])
def test_depth_rejects_invalid_frames(bad_layout):
    raw = b"short" if bad_layout else bytes(WIDTH * HEIGHT * 2)
    scale = 1.0 if bad_layout else float("nan")
    with pytest.raises(ValueError):
        encode_depth(raw, scale)


@pytest.mark.parametrize("fps", [None, 0, 31, True, 12.5])
def test_depth_rejects_invalid_publish_rate(fps):
    config = {} if fps is None else {"depth_publish_fps": fps}
    with pytest.raises(ValueError, match="depth_publish_fps must be an integer"):
        create_depth_card(config, None, "test")


def test_capture_skips_encoding_excess_frames_and_resumes_without_a_burst(monkeypatch):
    arrivals = iter(enumerate((0, .033, .065, .098, .132, .50, .501, .535, .566), 1))
    stop = threading.Event()
    clock = 20.0
    encoded, published = [], []

    def wait(*_):
        nonlocal clock
        sample = next(arrivals, None)
        if sample is None:
            stop.set()
            return None
        frame, offset = sample
        clock = 20.0 + offset
        return frame

    def read(_stack, frame):
        encoded.append(frame)
        return frame, b"depth"

    sdk = SimpleNamespace(
        device=lambda *_: 1, depth_profile=lambda *_: 1,
        own=lambda _stack, handle, _release: handle,
        bind=lambda name, *_: wait if name == "pipeline_wait_for_frameset" else lambda *_: 1,
    )
    monkeypatch.setattr(orbbec, "SDK", lambda _: sdk)
    monkeypatch.setattr(orbbec, "time", SimpleNamespace(monotonic=lambda: clock))
    monkeypatch.setattr(orbbec, "get_intrinsic", lambda *_: None)
    monkeypatch.setattr(orbbec, "depth_reader", lambda _: read)
    orbbec.capture("gmsl2-0", stop, lambda _captured, stamp, *_: published.append(stamp), 15)

    assert encoded == published == [1, 3, 5, 6, 9]


def test_depth_saves_configuration_and_reports_missing_camera_link_on_start():
    camera = object.__new__(_DepthStream)
    camera.uid = ""
    camera.topic = {"topic": "/rokae_helios/camera/depth/visual_depth", "format": "image/depth-zlib"}
    card = DepthSensorCard(camera, None)
    args = {"instance_id": "test-card"}
    assert card.dispatch("config", {**args, "position": "head"}) == {
        "state": "configured", "position": "head", "topic_out": [camera.topic],
    }
    with pytest.raises(ValueError, match="GMSL2 links"):
        card.dispatch("start", args)
    assert not card.active_positions


@pytest.fixture
def depth_ros(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(
        QoSProfile=lambda **kwargs: kwargs,
        ReliabilityPolicy=SimpleNamespace(BEST_EFFORT="best_effort"),
        HistoryPolicy=SimpleNamespace(KEEP_LAST="keep_last"),
        DurabilityPolicy=SimpleNamespace(VOLATILE="volatile"),
    ))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(
        CompressedImage=lambda: SimpleNamespace(header=SimpleNamespace())))
    messages = {}
    context, active_nodes, destroyed = object(), [], []

    def create_publisher(_message_type, topic, qos):
        assert qos == {"reliability": "best_effort", "history": "keep_last",
                       "depth": 1, "durability": "volatile"}
        messages[topic] = []
        return SimpleNamespace(publish=messages[topic].append)

    def create_node(name, *, context, start_parameter_services):
        assert not start_parameter_services and context is ros2.ctx_core
        return SimpleNamespace(
            name=name, create_publisher=create_publisher,
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=object)),
            destroy_node=lambda: destroyed.append(name),
        )

    ros2 = SimpleNamespace(ctx_core=context, executor_core=SimpleNamespace(
        add_node=active_nodes.append, remove_node=active_nodes.remove))
    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=create_node))
    return ros2, messages, active_nodes, destroyed


def test_depth_card_publishes_independent_head_and_chest_frames(monkeypatch, depth_ros):
    ros2, messages, active_nodes, _ = depth_ros
    head_topic = "/rokae_helios/camera/depth/visual_depth"
    chest_topic = "/rokae_helios/camera/chest/depth/visual_depth"
    config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    card = create_depth_card(config, ros2, "rokae_helios")
    head, chest = card.streams["head"], card.streams["chest"]
    assert (head.uid, chest.uid) == ("gmsl2-0", "gmsl2-2")

    monkeypatch.setattr("rokae.helios.depth.capture", lambda _uid, stop, _publish, _fps: stop.wait())
    definition = card.get_tool()
    assert definition["name"] == "camera_depth" and definition["type"] == "sensor"
    assert "13 fps" in definition["description"]
    assert definition["multiInstance"]
    assert definition["topic_out"] == [{"format": "image/depth-zlib"}]
    assert {name: action["params"] for name, action in definition["inputSchema"]["x-action-params"].items()} == {
        "config": ["position"], "start": [], "stop": [], "info": [],
    }
    position_schema = definition["configSchema"]["properties"]["position"]
    assert position_schema["scope"] == "instance"
    assert [choice["const"] for choice in position_schema["oneOf"]] == ["head", "chest"]
    card.start()
    discovery = card.dispatch("info", {})
    assert discovery["topic_out"] == [head.topic, chest.topic]
    cameras = [parse_camera_info(declaration) for declaration in discovery["camera_info"]]
    assert [(camera.topic, camera.id) for camera in cameras] == [
        (head_topic, head.camera_id), (chest_topic, chest.camera_id),
    ]
    for camera in cameras:
        assert (camera.format, camera.width, camera.height) == ("image/depth-zlib", WIDTH, HEIGHT)
        assert camera.K is None and camera.source == "unknown"
    assert head.thread is chest.thread is None
    with pytest.raises(ValueError, match="instance_id is required"):
        card.dispatch("start", {})
    with pytest.raises(ValueError, match="instance_id is required"):
        card.dispatch("stop", {})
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
    assert not active_nodes
    for args, stream in ((head_args, head), (chest_args, chest)):
        started = card.dispatch("start", args)
        assert started["state"] == "running"
        assert started["topic_out"] == [stream.topic]
        assert card.dispatch("info", args)["state"] == "waiting"
    assert active_nodes == [head.node, chest.node]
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
        assert info["state"] == "online"
        assert info["topic_out"] == [stream.topic]
        assert len(info["camera_info"]) == 1
        assert info["camera_info"][0]["id"] == stream.camera_id
        assert info["camera_info"][0]["K"][0] == focal
        assert info["state"] == "online"
        assert info["fps"] == 13

    assert card.dispatch("stop", chest_args) == {"state": "idle"}
    chest.join()
    assert active_nodes == [head.node]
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
    card.join()
    assert head.stop_capture.is_set() and chest.stop_capture.is_set()
    assert not active_nodes


def test_depth_stop_releases_the_capture_worker_and_publisher(monkeypatch, depth_ros):
    ros2, _, active_nodes, destroyed = depth_ros
    started, released = threading.Event(), threading.Event()

    def capture(uid, stop, _publish, fps):
        assert uid == "gmsl2-0"
        assert fps == 12
        started.set()
        if stop.wait(timeout=2):
            released.set()

    monkeypatch.setattr("rokae.helios.depth.capture", capture)
    card = create_depth_card({
        "depth_cameras": {"head": "gmsl2-0", "chest": "gmsl2-2"},
        "depth_publish_fps": 12,
    }, ros2, "test")
    stream = card.streams["head"]
    stream.start()
    try:
        assert started.wait(timeout=1)
    finally:
        stream.stop()
        stream.join()
    assert released.is_set()
    assert not stream.thread.is_alive()
    assert not active_nodes
    assert destroyed == ["helios_depth_gmsl2_0"]
