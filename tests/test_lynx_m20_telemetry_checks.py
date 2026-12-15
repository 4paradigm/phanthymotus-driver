"""Exercise the actual M20 registration and wire protocol with an in-memory Core."""
import importlib.util
import json
import sys
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
BASE = "/robot_a/lynx_m20/"
GROUPS = {
    "joints": ("joint_field_coverage", "joint_thermal_offsets", "joint_torque_rank",
               "joint_travel_window", "joint_status_bit_census"),
    "motion_info": ("motion_height_baseline", "motion_state_dwell", "motion_counter_audit"),
    "imu": ("imu_estimate_coverage", "imu_force_direction", "imu_stamp_jitter",
            "imu_gyro_noise_budget", "imu_pose_increment"),
}
SOURCES = {name: key for key, cards in GROUPS.items() for name in cards}
HEIGHT, DWELL, COUNTER = GROUPS["motion_info"]
WIRE = {"action": "start", "input_topic": BASE + "motion_info"}
READ = {"action": "read"}


def message(index=0, height=0.25):
    return SimpleNamespace(data=json.dumps({
        "header": {"stamp": {"sec": 100, "nanosec": index * 20000000}, "frame_id": index},
        "data": {"motion_state": {"state": 1}, "gait_state": {"gait": 0}, "height": height},
    }))


class Core:
    def __init__(self):
        self.subs, self.pubs = {}, {}

    def create_subscription(self, kind, topic, callback, depth):
        assert kind is SimpleNamespace and topic not in self.subs
        self.subs[topic] = callback
        return callback

    def destroy_subscription(self, sub):
        topic, = [topic for topic, callback in self.subs.items() if callback is sub]
        self.subs.pop(topic)

    def create_publisher(self, kind, topic, depth):
        assert kind is SimpleNamespace and topic not in self.pubs
        self.pubs[topic] = Mock(topic=topic)
        return self.pubs[topic]

    def destroy_publisher(self, pub):
        assert self.pubs.pop(pub.topic) is pub

    def emit(self, msg):
        self.subs[WIRE["input_topic"]](msg)


@pytest.fixture
def factory(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT))
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=SimpleNamespace))
    from common.vendor_runtime import DriverBundle
    spec = importlib.util.spec_from_file_location("m20_checks_device", DRIVER / "device.py")
    device = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(device)

    def build(variant="standard", **options):
        keys = list(GROUPS) + (["odometry"] if variant == "pro" else [])
        streams = {k: {"topic": BASE + k, "robot_topic": "/" + k.upper(),
                       "format": "data/odometry" if k == "odometry" else "data/json"} for k in keys}
        nodes = Mock(is_pro=variant == "pro", core=Core(), streams=streams, rtsp_streams={},
                     motion_event_topic=BASE + "motion_events")
        nodes.robot.resolve_topic_name.side_effect = lambda name, **kwargs: name
        device.M20Nodes = Mock(return_value=nodes)
        plugins = device.build_plugins(dict(model_variant=variant, **options), "robot_a", None)
        return DriverBundle(plugins), nodes.core

    return device, build


@pytest.fixture
def rig(factory):
    bundle, core = factory[1](telemetry_checks=True)
    bundle.start_all()
    assert not core.subs and not core.pubs
    yield bundle.dispatch, core
    bundle.stop_all()
    assert not core.subs and not core.pubs


@pytest.mark.parametrize("variant", ["standard", "pro"])
def test_opt_in_catalog_and_independent_wires(factory, variant):
    build = factory[1]
    assert yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf8"))["telemetry_checks"] is False
    original = build(variant)[0].get_all_tools()
    assert build(variant, telemetry_checks=False)[0].get_all_tools() == original
    bundle, core = build(variant, telemetry_checks=True)
    tools = bundle.get_all_tools()
    assert len({t["name"] for t in tools}) == len(tools) == len(original) + 13
    assert [t for t in tools if t["name"] not in SOURCES] == original
    for item in tools:
        name = item["name"]
        if name not in SOURCES:
            continue
        assert item["type"] == "processor" and not item["multiInstance"]
        assert item["topic_in"] == [{"format": "data/json", "desc": SOURCES[name]}]
        assert item["topic_out"] == [{"topic": BASE + name, "format": "data/json"}]
        assert bundle.dispatch(name, READ)["topic_out"] == item["topic_out"]
        waiting = bundle.dispatch(name, {"action": "start", "input_topics": [BASE + SOURCES[name]]})
        assert waiting["data_status"] == "waiting_for_data" and waiting["sample_count"] == 0
    assert set(core.subs) == {BASE + source for source in GROUPS}
    assert set(core.pubs) == {BASE + name for name in SOURCES}
    bundle.stop_all()
    assert not core.pubs and not core.subs
    with pytest.raises(RuntimeError):
        bundle.dispatch(HEIGHT, WIRE)


@pytest.mark.parametrize("bad", ["true", 0, 1, None, {}])
def test_validate_switch_before_creating_nodes(factory, bad):
    device, build = factory
    with pytest.raises(ValueError, match="telemetry_checks"):
        build(telemetry_checks=bad)
    device.M20Nodes.assert_not_called()


@pytest.mark.parametrize("args", [{}, {"input_topics": []}, {"input_topic": BASE + "imu"},
                                  {"input_topic": "/other/lynx_m20/motion_info"},
                                  {"input_topic": BASE + HEIGHT}, {"input_topic": ""},
                                  {"input_topics": [BASE + "motion_info"] * 2},
                                  {"input_topics": [BASE + "imu"], **WIRE}])
def test_bad_wire_does_not_allocate_or_replace(rig, args):
    call, core = rig
    for running in (False, True):
        with pytest.raises(ValueError, match="motion_info"):
            call(HEIGHT, {"action": "start", **args})
        assert bool(core.subs) == bool(core.pubs) == running
        call(HEIGHT, WIRE)
    core.emit(message())
    assert call(HEIGHT, READ)["result"]["height_raw"] == 0.25


def test_shared_decode_independent_stop_and_restart(rig, monkeypatch):
    call, core = rig
    for name in (HEIGHT, DWELL, COUNTER):
        call(name, WIRE)
    decoder = Mock(wraps=json.loads)
    with monkeypatch.context() as patch:
        patch.setattr(json, "loads", decoder)
        core.emit(message())
        call(HEIGHT, WIRE)
        core.emit(message(1, .5))
        assert decoder.call_count == 2
    result = call(HEIGHT, READ)["result"]
    assert result["relative_height_raw"] == .25
    output = core.pubs[BASE + HEIGHT].publish.call_args.args[0]
    assert json.loads(output.data) == {"card": HEIGHT, "source_card": "motion_info", "result": result}
    for _ in range(2):
        assert call(HEIGHT, {"action": "stop"})["state"] == "idle"
    core.emit(message(2, .75))
    assert call(HEIGHT, READ)["result"] is None
    assert call(COUNTER, {})["sample_count"] == 3
    assert call(DWELL, READ)["result"]["current_s"] == pytest.approx(.04)
    call(HEIGHT, WIRE)
    core.emit(message(3, .75))
    assert call(HEIGHT, READ)["result"]["relative_height_raw"] == 0
    assert call(HEIGHT, READ)["sample_count"] == 1


@pytest.mark.parametrize("payload", ["{", "[]", "null", "{}", "x" * 65537, 17, "[" * 1500],
                         ids=["truncated", "array", "null", "missing", "oversized", "number", "deep"])
def test_invalid_sample_does_not_leave_a_valid_reading(rig, payload):
    call, core = rig
    call(HEIGHT, WIRE)
    core.emit(message())
    core.emit(SimpleNamespace(data=payload))
    reading = call(HEIGHT, READ)
    assert reading["data_status"] == "error" and reading["result"] is None
    assert reading["invalid_sample_count"] == 1 and reading["sample_count"] == 1
    assert core.pubs[BASE + HEIGHT].publish.call_count == 1
    core.emit(message(1, .5))
    assert call(HEIGHT, READ)["result"]["relative_height_raw"] == 0


def test_bad_field_and_publish_failure_are_local(rig):
    call, core = rig
    for name in (HEIGHT, COUNTER):
        call(name, WIRE)
    core.emit(message(0, False))
    assert call(HEIGHT, READ)["invalid_sample_count"] == 1
    publisher = core.pubs[BASE + HEIGHT].publish
    publisher.side_effect = RuntimeError("publish failed")
    core.emit(message(1))
    error = call(HEIGHT, READ)
    assert error["publish_error_count"] == 1 and error["result"] is None
    publisher.side_effect = None
    core.emit(message(2, .5))
    assert call(HEIGHT, READ)["result"]["relative_height_raw"] == 0
    assert call(COUNTER, READ)["sample_count"] == 3
    assert call(COUNTER, READ)["result"]["status"] == "forward"


def test_expiry_resets_history_even_without_a_read(rig, monkeypatch):
    call, core = rig
    now = 5
    monkeypatch.setattr(sys.modules["telemetry_checks"], "time", SimpleNamespace(monotonic=lambda: now))
    call(HEIGHT, WIRE)
    core.emit(message())
    now += 6
    assert call(HEIGHT, READ)["data_status"] == "stale"
    assert call(HEIGHT, READ)["result"] is None
    core.emit(message(1, .5))
    now += 6
    core.emit(message(2, .75))
    assert call(HEIGHT, READ)["result"]["relative_height_raw"] == 0


def test_subscription_error_and_late_callback(rig, monkeypatch):
    call, core = rig
    with monkeypatch.context() as patch:
        patch.setattr(core, "create_subscription", Mock(side_effect=RuntimeError("no DDS")))
        with pytest.raises(RuntimeError, match="no DDS"):
            call(HEIGHT, WIRE)
    assert not core.pubs and not core.subs
    call(HEIGHT, WIRE)
    old_callback, = core.subs.values()
    call(HEIGHT, {"action": "stop"})
    assert not core.pubs and not core.subs
    call(HEIGHT, WIRE)
    old_callback(message())
    assert call(HEIGHT, READ)["data_status"] == "waiting_for_data"
    core.emit(message(1, .75))
    assert call(HEIGHT, READ)["sample_count"] == 1


def test_teardown_can_drain_a_callback_without_deadlock(rig, monkeypatch):
    call, core = rig
    call(HEIGHT, WIRE)
    destroy = core.destroy_subscription

    def drain(callback):
        thread = threading.Thread(target=callback, args=(message(),), daemon=True)
        thread.start()
        thread.join(timeout=2)
        assert not thread.is_alive()
        destroy(callback)

    monkeypatch.setattr(core, "destroy_subscription", drain)
    assert call(HEIGHT, {"action": "stop"})["sample_count"] == 0
    assert not core.pubs and not core.subs
