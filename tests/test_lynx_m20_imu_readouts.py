"""Exercise the M20 IMU cards through the real bundle, with in-memory Core topics."""
import importlib.util
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
BASE = "/host/lynx_m20/"
SOURCE = BASE + "imu"
TILT, RATE, RMS, CADENCE = CARDS = (
    "imu_tilt", "imu_rotation_rate", "imu_accel_variation", "imu_stamp_cadence")
START = {"action": "start", "input_topic": SOURCE}


def imu(ns=2, *, x=0., frame="imu_link", sec=1_700_000_000):
    return {
        "header": {"frame_id": frame, "stamp": {"sec": sec, "nanosec": ns}},
        "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.},
        "angular_velocity": {"x": .3, "y": .4, "z": 0.},
        "linear_acceleration": {"x": x, "y": 0., "z": 9.81},
        "orientation_covariance": [0.] * 9, "angular_velocity_covariance": [0.] * 9,
        "linear_acceleration_covariance": [0.] * 9,
    }


class Core:
    def __init__(self):
        self.pubs = {}
        self.callbacks = []

    def create_publisher(self, kind, topic, depth):
        assert kind is SimpleNamespace and topic not in self.pubs
        self.pubs[topic] = Mock(topic=topic)
        return self.pubs[topic]

    def destroy_publisher(self, pub):
        removed = self.pubs.pop(pub.topic)
        assert removed is pub

    def create_subscription(self, kind, topic, callback, depth):
        assert kind is SimpleNamespace and topic == SOURCE
        self.callbacks.append(callback)
        return callback

    def destroy_subscription(self, callback):
        self.callbacks.remove(callback)

    def emit(self, sample):
        for callback in self.callbacks:
            callback(SimpleNamespace(data=json.dumps(sample)))

    def result(self, name):
        packet = json.loads(self.pubs[BASE + name].publish.call_args.args[0].data)
        assert packet["card"] == name and packet["source_card"] == "imu"
        return packet["result"]


@pytest.fixture
def build(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT))
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=SimpleNamespace))
    from common.vendor_runtime import DriverBundle
    spec = importlib.util.spec_from_file_location("m20_imu_device", DRIVER / "device.py")
    device = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(device)

    def make(variant="pro", **options):
        core = Core()
        topics = {"imu": "/IMU", "gps": "/GPS", "joints": "/JOINTS_DATA"}
        if variant == "pro":
            topics["odometry"] = "/ODOM"
        streams = {name: {"topic": BASE + name, "robot_topic": topic,
                          "format": "data/odometry" if name == "odometry" else "data/json"}
                   for name, topic in topics.items()}
        nodes = Mock(core=core, streams=streams, rtsp_streams={}, is_pro=variant == "pro",
                     motion_event_topic=BASE + "motion_events")
        nodes.robot.resolve_topic_name.side_effect = lambda topic, **kwargs: topic
        device.M20Nodes = Mock(return_value=nodes)
        plugins = device.build_plugins(dict(model_variant=variant, **options), "host", None)
        return DriverBundle(plugins), core

    return device, make


@pytest.fixture
def rig(build):
    bundle, core = build[1](imu_readouts=True)
    bundle.start_all()
    assert not core.callbacks and not core.pubs
    yield bundle.dispatch, core
    bundle.stop_all()
    assert not core.callbacks and not core.pubs


@pytest.mark.parametrize("variant", ["standard", "pro"])
def test_opt_in_preserves_existing_catalog(build, variant):
    def catalog(**options):
        definitions = build[1](variant, **options)[0].get_all_tools()
        tools = {d["name"]: d for d in definitions}
        assert len(definitions) == len(tools)
        return tools
    original = catalog()
    assert original == catalog(imu_readouts=False)
    enabled = catalog(imu_readouts=True)
    assert enabled.keys() - original.keys() == set(CARDS)
    for name in CARDS:
        card = enabled.pop(name)
        assert card["type"] == "processor" and card["topic_in"][0]["format"] == "data/json"
    assert enabled == original


@pytest.mark.parametrize("value", [0, 1, "true", None, {}])
def test_invalid_setting_precedes_node_creation(build, value):
    device, make = build
    with pytest.raises(ValueError):
        make(imu_readouts=value)
    device.M20Nodes.assert_not_called()


def test_canvas_preview_and_wiring(rig):
    call, core = rig
    for args in ({}, {"action": "info", "input_topic": ""}, {"action": "read"}, {"action": "configure"}):
        info = call(TILT, args)
        assert not info["active"] and info["data_status"] == "idle"
        assert info["topic_out"] == [{"topic": BASE + TILT, "format": "data/json"}]
    for wire in ({}, {"input_topic": ""}, {"input_topic": "/other/lynx_m20/imu"},
                 {"input_topic": BASE + RATE}, {"input_topics": [SOURCE, SOURCE]},
                 {"input_topic": SOURCE, "input_topics": ["/IMU"]}):
        with pytest.raises(ValueError):
            call(TILT, {"action": "start", **wire})
    assert not core.callbacks and not core.pubs
    assert call(TILT, {"action": "start", "input_topics": [SOURCE]})["data_status"] == "waiting_for_data"
    call(TILT, START)
    assert len(core.callbacks) == 1


def test_independent_stop_restart_and_late_callbacks(rig):
    call, core = rig
    call(TILT, START)
    old = core.callbacks[0]
    call(RATE, START)
    core.emit(imu())
    assert core.result(TILT)["tilt_deg"] == 0
    assert core.result(RATE)["magnitude_rad_s"] == pytest.approx(.5)
    assert core.result(RATE)["magnitude_deg_s"] == pytest.approx(math.degrees(.5))
    for sign in (1, -1):
        sample = imu()
        sample["orientation"].update(x=sign * math.sqrt(.5), w=sign * math.sqrt(.5))
        core.emit(sample)
        assert core.result(TILT)["tilt_deg"] == pytest.approx(90.)
    assert call(TILT, {"action": "stop"})["data_status"] == "idle"
    assert len(core.callbacks) == 1 and BASE + TILT not in core.pubs
    core.emit(imu())
    assert call(RATE, {})["sample_count"] == 4
    call(TILT, START)
    old(SimpleNamespace(data=json.dumps(imu())))
    assert call(TILT, {})["sample_count"] == 0
    core.pubs[BASE + TILT].publish.assert_not_called()


def test_read_hides_expired_or_invalid_results(rig, monkeypatch):
    import imu_readouts
    call, core = rig
    clock = Mock(return_value=100.)
    monkeypatch.setattr(imu_readouts, "time", SimpleNamespace(monotonic=clock))
    call(TILT, START)
    core.emit(imu())
    assert call(TILT, {"action": "read"})["result"] == core.result(TILT)
    clock.return_value += 6
    stale = call(TILT, {"action": "read"})
    assert stale["data_status"] == "stale" and stale["result"] is None
    core.emit(imu())
    bad = imu()
    bad["orientation"]["w"] = 0.
    core.emit(bad)
    error = call(TILT, {"action": "read"})
    assert error["data_status"] == "error" and error["result"] is None
    assert error["sample_count"] == 2 and error["invalid_sample_count"] == 1


def test_cadence_uses_source_nanoseconds(rig):
    call, core = rig
    call(CADENCE, START)
    for ns, state in [(2, "first_in_frame"), (2, "duplicate"), (20_000_002, "interval"), (1, "clock_reversed")]:
        core.emit(imu(ns))
        result = core.result(CADENCE)
        assert result["state"] == state
        assert result["source_rate_hz"] == (50. if state == "interval" else None)
        if state == "interval":
            assert result["interval_ms"] == 20.
    core.emit(imu(1_000_000_000))
    core.emit(imu(0, sec=0))
    assert call(CADENCE, {})["invalid_sample_count"] == 2
    core.emit(imu())
    assert core.result(CADENCE)["state"] == "first_in_frame"


def test_acceleration_window_and_discontinuities(rig):
    call, core = rig
    call(RMS, START)
    for i in range(24):
        core.emit(imu(i * 10_000_000, x=(-1.) ** i))
    assert core.result(RMS)["window_samples"] == 16
    assert core.result(RMS)["rms_m_s2"] == pytest.approx(1.)
    core.emit(imu(800_000_000))
    assert core.result(RMS)["rms_m_s2"] is None
    core.emit(imu(810_000_000, frame="other"))
    assert core.result(RMS)["window_samples"] == 1
    core.emit(imu(820_000_000, frame="other"))
    assert core.result(RMS)["rms_m_s2"] == 0
    core.emit(imu(830_000_000, frame="other", x=float("inf")))
    assert call(RMS, {})["data_status"] == "error"
    core.emit(imu(840_000_000, frame="other"))
    assert core.result(RMS)["window_samples"] == 1


@pytest.mark.parametrize("name,field", [(TILT, "orientation"), (RATE, "angular_velocity"),
                                        (RMS, "linear_acceleration")])
def test_missing_estimate_and_invalid_numbers_never_publish(rig, name, field):
    call, core = rig
    call(name, START)
    sample = imu()
    sample[field + "_covariance"][0] = -1
    core.emit(sample)
    for bad in (True, "0", float("nan")):
        sample = imu()
        sample[field]["x"] = bad
        core.emit(sample)
    assert call(name, {})["invalid_sample_count"] == 4
    core.pubs[BASE + name].publish.assert_not_called()
    core.emit(imu())
    assert call(name, {})["data_status"] == "fresh"


def test_subscription_rollback_and_publish_failure(rig, monkeypatch):
    call, core = rig
    with monkeypatch.context() as patch:
        patch.setattr(core, "create_subscription", Mock(side_effect=RuntimeError("subscription failed")))
        with pytest.raises(RuntimeError):
            call(CADENCE, START)
    assert not core.pubs and not call(CADENCE, {})["active"]
    call(CADENCE, START)
    core.emit(imu())
    publisher = core.pubs[BASE + CADENCE]
    publisher.publish.side_effect = RuntimeError("publish failed")
    core.emit(imu(10))
    info = call(CADENCE, {})
    assert info["publish_error_count"] == 1 and info["invalid_sample_count"] == 0
    assert info["sample_count"] == 1 and info["data_status"] == "error"
    publisher.publish.side_effect = None
    core.emit(imu(20))
    assert core.result(CADENCE)["state"] == "first_in_frame"
    call(CADENCE, {"action": "stop"})
    info = call(CADENCE, START)
    assert info["sample_count"] == info["invalid_sample_count"] == info["publish_error_count"] == 0
