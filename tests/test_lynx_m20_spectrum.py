from types import SimpleNamespace as NS

import numpy as np
import pytest

from deep_robotics.lynx_m20.body_spectrum import Spectrum, SpectrumPlugin


def frame(i, rate=100, axis=0, hz=13):
    t = i / rate
    a = np.array([0., 0., 9.80665])
    a[axis] += np.sin(2*np.pi*hz*t)
    return NS(header=NS(stamp=NS(sec=int(t), nanosec=round(t % 1 * 1e9)), frame_id="imu"),
              orientation=NS(x=0, y=0, z=0, w=1), orientation_covariance=[0]*9,
              linear_acceleration=NS(x=a[0], y=a[1], z=a[2]), linear_acceleration_covariance=[0]*9)


@pytest.mark.parametrize("axis,rate", [(0, 100), (1, 125), (2, 200)])
def test_tone(axis, rate):
    s = Spectrum()
    out = [p for i in range(3*rate+1) if (p := s.add(frame(i, rate, axis)))]
    assert len(out) == 2
    for p in out:
        assert p["valid_ratio"] == 1
        assert p["sample_rate_hz"] == pytest.approx(rate)
        for j, power in enumerate(p["psd"].values()):
            if j == axis:
                assert abs(p["frequency_hz"][np.argmax(power)] - 13) <= .5
                assert sum(power)*.5 == pytest.approx(.5, abs=.001)
            else:
                assert max(power) == 0


def test_tilt():
    s = Spectrum()
    for i in range(201):
        m = frame(i)
        m.orientation.x = m.orientation.w = 2**-.5
        m.linear_acceleration = NS(x=0, y=9.80665, z=0)
        p = s.add(m)
    assert np.max(list(p["psd"].values())) < 1e-24


@pytest.mark.parametrize("lost", [10, 11])
def test_loss(lost):
    s = Spectrum()
    for i in range(201):
        if i not in range(50, 50+lost):
            p = s.add(frame(i))
    if lost == 10:
        assert p["valid_ratio"] == .95
    else:
        assert p is None


def test_reset_and_bad_orientation():
    s = Spectrum()
    for i in range(201):
        s.add(frame(i))
    assert s.latest
    s.add(frame(0))
    assert s.latest is None
    for i in range(1, 201):
        m = frame(i)
        m.orientation_covariance[0] = -1
        assert s.add(m) is None
    for i in range(201, 402):
        s.add(frame(i, hz=8))
    assert s.latest["frequency_hz"][np.argmax(s.latest["psd"]["x"])] == 8


def test_pro_bundle(monkeypatch):
    import json
    import sys
    from pathlib import Path
    from unittest.mock import Mock

    from common.vendor_runtime import DriverBundle
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
    from deep_robotics.lynx_m20 import device

    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=NS))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", NS(Imu=object))
    monkeypatch.setitem(sys.modules, "rclpy.qos", NS(qos_profile_sensor_data=object()))
    nodes = Mock(streams={})
    monkeypatch.setattr(device, "M20Nodes", lambda *a: nodes)
    config = {"model_variant": "pro", "battery": {"enabled": False}}
    nodes.is_pro = False
    assert not any(isinstance(p, SpectrumPlugin) for p in device.build_plugins(config, "", Mock()))
    nodes.is_pro = True
    plugins = device.build_plugins(config, "", Mock())
    card, = [p for p in plugins if isinstance(p, SpectrumPlugin)]
    bundle = DriverBundle([card])
    card.start()
    _, topic, callback, _ = nodes.robot.create_subscription.call_args.args
    assert topic == "/IMU"
    assert nodes.core.create_publisher.call_args.args[1] == "/lynx_m20/body_spectrum/state"
    assert card.dispatch("info", {})["state"] == "ready"
    card.dispatch("start", {})
    publish = nodes.core.create_publisher.return_value.publish
    for i in range(201):
        callback(frame(i))
    payload = json.loads(publish.call_args.args[0].data)
    assert bundle.dispatch("body_spectrum", {"action": "snapshot"}) == dict(payload, state="ready")
    card.updated -= 3
    assert card.dispatch("snapshot", {})["state"] == "unavailable"
    card.dispatch("stop", {})
    for i in range(201, 301):
        callback(frame(i))
    assert publish.call_count == 1
    card.dispatch("start", {})
    callback(frame(1))
    assert card.dispatch("snapshot", {})["state"] == "unavailable"
    card.stop()
    nodes.robot.destroy_subscription.assert_called_once()


def test_jitter_and_duplicate_stamps():
    s = Spectrum()
    for i in range(1001):
        m = frame(i, rate=499.8)
        m.header.stamp.nanosec += (i % 3)*90000
        p = s.add(m)
        assert s.add(m) is None
    assert p and p["valid_ratio"] >= .99
    assert p["sample_rate_hz"] == pytest.approx(499.8, abs=.25)
    assert abs(p["frequency_hz"][np.argmax(p["psd"]["x"])] - 13) <= .5
