"""Hardware ownership, MCP catalogue and supervised motion with recording SDKs."""

import json
import threading
from contextlib import ExitStack
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.request import Request, urlopen

import pytest
import yaml

from agilex.piper_dual import hardware
from agilex.piper_dual.main import build_plugins
from common.vendor_runtime import DriverBundle, make_handler
from scripts.check_service_yml import check, env_map
from test_piper_intent import IntentDriver
from test_piper_unified import fast_execute

ROOT = Path(__file__).resolve().parents[1] / "agilex/piper_dual"


def config(tmp_path):
    settings = yaml.safe_load((ROOT / "config.yaml").read_text())
    settings["data_dir"] = str(tmp_path)
    for side in ("left", "right"):
        settings["arms"][side]["data_dir"] = str(tmp_path / side)
    return settings


@pytest.fixture
def pair(tmp_path, monkeypatch):
    monkeypatch.setenv("PIPER_MOTION_ENABLED", "1")
    monkeypatch.setenv("PIPER_CAMERA_ENABLED", "0")
    plugins = build_plugins(config(tmp_path), "piper_dual", None)
    bundle = DriverBundle(plugins)
    for sensors in plugins[:2]:
        sensors.runtime.factory = IntentDriver
        sensors.joints.auto_connect = False
        sensors.runtime.connected()
    monkeypatch.setattr(hardware, "adapter_serial", lambda interface: interface)
    try:
        yield bundle
    finally:
        bundle.stop_all()


def test_official_service_fragment():
    path = ROOT / "deploy/service.yml"
    assert check(path, "agilex/piper_dual")[0] == []
    service = yaml.safe_load(path.read_text())["agilex-piper-dual"]
    env = env_map(service["environment"])
    assert service["network_mode"] == "host"
    assert env["ROS_DOMAIN_ID"] == "42"
    assert env["PIPER_MOTION_ENABLED"] == "${PIPER_MOTION_ENABLED:-0}"
    assert service["logging"] == {"driver": "local", "options": {"max-size": "10m", "max-file": "3"}}
    for directory in ("piper_a", "piper_b", "piper_dual"):
        prefix = f"/opt/phanthy-motus/data/{directory}"
        assert f"{prefix}:{prefix}" in service["volumes"]
    wrist = yaml.safe_load((ROOT / "deploy/wrists.compose.yml").read_text())["services"]["agilex-piper-dual"]
    assert len(wrist["devices"]) == 2


@pytest.mark.parametrize("driver", ["piper", "piper_dual"])
def test_both_images_build_from_the_shared_package(driver):
    root = ROOT.parent / driver
    descriptor = yaml.safe_load((root / "driver.yaml").read_text())
    assert descriptor["build_context_extras"] == ["../../common", "../piper_shared"]
    dockerfile = (root / "Dockerfile").read_text()
    for source in ("requirements.txt", "*.py", "resource/"):
        assert f"COPY piper_shared/{source} /work/agilex/piper_shared/" in dockerfile
    assert "pyrealsense2" not in (ROOT.parent / "piper_shared/requirements.txt").read_text()
    assert ("pyrealsense2" in dockerfile) == (driver == "piper")


def test_direct_sensor_dispatch_defaults_to_joints_and_preserves_camera_selection(pair):
    left = pair.plugins[0]
    assert left.dispatch("start", {})["state"] == "running"
    assert left.dispatch("info", {})["topic_out"] == left.get_tools()[0]["topic_out"]
    assert left.dispatch("stop", {})["state"] == "idle"
    assert left.dispatch("left_camera", {})["topic_out"] == left.get_tools()[1]["topic_out"]
    assert left.camera.settings["fourcc"] == "MJPG"


def test_real_catalogue_and_topic_specific_models(pair):
    descriptor = yaml.safe_load((ROOT / "driver.yaml").read_text())
    assert descriptor["port"] == 15752
    handler = make_handler(lambda: pair, descriptor["name"], descriptor["id"])
    with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server:
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            req = Request(
                f"http://127.0.0.1:{server.server_port}/mcp",
                data=b'{"jsonrpc":"2.0","id":1,"method":"tools/list"}',
                headers={"Content-Type": "application/json"},
            )
            with urlopen(req, timeout=3) as response:
                tools = json.load(response)["result"]["tools"]
        finally:
            server.shutdown()
            thread.join()
    assert {t["name"]: t["type"] for t in tools} == {t["name"]: t["type"] for t in descriptor["cards"]}
    assert [t["name"] for t in tools if t["type"] == "actuator"] == ["dual_arm_joints"]
    for side in ("left", "right"):
        info = pair.dispatch(side + "_joints", {"action": "info"})
        model = pair.dispatch("model", {"topic": info["topic_out"][0]["topic"]})
        assert 'name="joint1"' in model["urdf"] and 'name="left_joint1"' not in model["urdf"]
        assert pair.dispatch(side + "_camera", {"action": "info"})["topic_out"][0]["format"] == "image/jpeg"
        with pytest.raises(ValueError):
            pair.dispatch(side + "_joints", {"action": "set_joints"})
    world = pair.dispatch("model", {"topic": "/piper_dual/piper/world/joints"})
    assert all(f'name="{s}_joint1"' in world["urdf"] for s in ("left", "right"))
    assert all(sensor.runtime.driver.arm.calls == [] for sensor in pair.plugins[:2])


@pytest.mark.parametrize("field", ["can_interface", "ros_namespace", "data_dir", "camera"])
def test_duplicate_station_bindings_are_rejected(tmp_path, field):
    settings = config(tmp_path)
    settings["arms"]["right"][field] = settings["arms"]["left"][field]
    with pytest.raises(ValueError):
        build_plugins(settings, "piper_dual", None)


def test_single_owner_moves_one_arm_without_mode_or_gripper_changes(pair, monkeypatch):
    left, right, world = pair.plugins
    monkeypatch.setattr(hardware, "execute_target", fast_execute)
    assert left.runtime is world.controllers["left"] and right.runtime is world.controllers["right"]
    assert left.runtime.snapshot()["serial"] == "can_a"
    for active, other in [(left, right), (right, left)]:
        before = list(other.runtime.driver.arm.calls)
        active.runtime.move([2, 11, -11, 1, 21, 1], lambda: None)
        assert active.runtime.snapshot()["joints_deg"] == [2, 11, -11, 1, 21, 1]
        assert other.runtime.driver.arm.calls == before
        assert [r[0] for r in active.runtime.driver.arm.calls] == ["mode", "joints"]
        assert active.runtime.driver.arm.calls[0][3] == 1


@pytest.mark.parametrize("reason", ["interrupt", "lost_board", "unconfirmed"])
def test_mid_motion_abort_preserves_ownership_until_worker_exits(pair, monkeypatch, reason):
    left, right, world = pair.plugins
    driver = left.runtime.driver
    ready = threading.Event()

    def blocking_move(*args, **kw):
        ready.set()
        assert driver.cancelled.wait(2)
        if reason == "unconfirmed":
            driver.arm.reached = False
        raise RuntimeError("move interrupted")

    monkeypatch.setattr(hardware, "execute_target", blocking_move)

    def monitor():
        if not ready.is_set():
            return
        assert left.runtime.gate.locked()
        if reason == "interrupt":
            world.dispatch("stop_calibration", {})
            assert driver.cancelled.wait(1)
        else:
            raise RuntimeError("lost board")

    error = hardware.StopUnconfirmed if reason == "unconfirmed" else RuntimeError
    world.resources = ExitStack()
    with (
        world.operation(world.name, "auto_calibrate"),
        pytest.raises(error, match="unconfirmed|interrupted|lost board"),
    ):
        left.runtime.move([2, 11, -11, 1, 21, 1], monitor)
    assert not left.runtime.gate.locked()
    assert driver.cancelled.is_set() and not right.runtime.driver.cancelled.is_set()
    assert not right.runtime.driver.arm.calls


def test_stop_during_mode_submission_only_sends_measured_hold(pair, monkeypatch):
    arm = pair.plugins[0].runtime
    sdk = arm.driver.arm
    initial = sdk.raw
    mode = sdk.MotionCtrl_2

    def stop_during_mode(*args):
        mode(*args)
        arm.interrupt()

    monkeypatch.setattr(sdk, "MotionCtrl_2", stop_during_mode)
    with pytest.raises(RuntimeError, match="cancelled|unconfirmed"):
        arm.move([2, 11, -11, 1, 21, 1], lambda: None)
    assert arm.driver.cancelled.wait(1)
    assert [args for command, args, *_ in sdk.calls if command == "joints"] == [initial]


def test_stalled_sdk_reports_stop_without_releasing_arm(pair, monkeypatch):
    left, right, world = pair.plugins
    arm = left.runtime
    driver = arm.driver
    entered, release = threading.Event(), threading.Event()

    def stalled(*args, **kwargs):
        assert threading.current_thread().daemon
        with driver._send_lock:
            entered.set()
            release.wait(3)

    def monitor():
        if entered.is_set():
            world.dispatch("stop_calibration", {})
            raise RuntimeError("Calibration cancelled")

    monkeypatch.setattr(hardware, "execute_target", stalled)
    monkeypatch.setattr(hardware, "STOP_TIMEOUT", 0.05)
    world.resources = ExitStack()
    try:
        with world.operation(world.name, "auto_calibrate"), pytest.raises(hardware.StopUnconfirmed):
            arm.move([2, 11, -11, 1, 21, 1], monitor)
        assert arm.gate.locked() and arm.cancel.is_set()
        assert not driver.cancelled.is_set()
        assert not right.runtime.driver.arm.calls
    finally:
        release.set()
    assert driver.cancelled.wait(1)
    assert arm.gate.acquire(timeout=1)
    arm.gate.release()
