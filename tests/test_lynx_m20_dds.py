from itertools import count
from pathlib import Path
from threading import Condition, Event, Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from deep_robotics.lynx_m20 import device
from deep_robotics.lynx_m20.battery_plugin import M20BatteryPlugin
from deep_robotics.lynx_m20.domain_bridge import CORE_PROFILE, CoreBridge, CoreBridgeError, read_loopback_profile
from scripts.check_service_yml import MOUNT, check, env_map


DRIVER = Path(device.__file__).parent
PROFILE = """<dds xmlns="http://www.eprosima.com"><profiles>
<transport_descriptors><transport_descriptor>
<transport_id>lo</transport_id><type>UDPv4</type>
<interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
</transport_descriptor></transport_descriptors>
<participant profile_name="local" is_default_profile="true"><rtps>
<userTransports><transport_id>lo</transport_id></userTransports>
<useBuiltinTransports>false</useBuiltinTransports>
</rtps></participant></profiles></dds>"""


@pytest.mark.parametrize("profile", [
    None, "<invalid>", PROFILE.replace("127.0.0.1", "192.0.2.1"),
    PROFILE.replace("false", "true"), PROFILE.replace('is_default_profile="true"', ""),
])
def test_invalid_core_profiles_fail_closed(tmp_path, profile):
    path = tmp_path / "dds-local.xml"
    if profile is not None:
        path.write_text(profile)
    with pytest.raises(ValueError, match="invalid Core Fast DDS profile"):
        read_loopback_profile(path)


def test_deployment_selects_loopback_profile_only_in_core_worker(tmp_path):
    path = tmp_path / "dds-local.xml"
    path.write_text(PROFILE)
    assert b"127.0.0.1" in read_loopback_profile(path)
    service_file = DRIVER / "deploy/service.yml"
    service = yaml.safe_load(service_file.read_text())["deep-robotics-lynx-m20"]
    env = env_map(service["environment"])
    assert "FASTRTPS_DEFAULT_PROFILES_FILE" not in env
    assert env["M20_CORE_FASTDDS_PROFILE"] == CORE_PROFILE and MOUNT in service["volumes"]
    assert yaml.safe_load((DRIVER / "config.yaml").read_text())["ros"]["core_domain_id"] is None
    assert not check(service_file, "deep_robotics/lynx_m20")[0]


@pytest.fixture
def buffered_bridge():
    bridge = CoreBridge.__new__(CoreBridge)
    bridge._closed = Event()
    bridge._failure = None
    bridge._process = SimpleNamespace(is_alive=lambda: True)
    bridge._publish_ready = Condition()
    bridge._topics = {}
    bridge._ready = {}
    bridge._generations = count()
    bridge.request = Mock()
    return bridge


def test_topic_buffers_keep_latest_state_and_round_robin_ordered_events(buffered_bridge):
    bridge = buffered_bridge
    bridge.create_publisher(object, "/lidar", 10)
    bridge.create_publisher(object, "/battery", 10)
    bridge.create_publisher(object, "/motion_events", 2, ordered=True)
    for index in range(100):
        bridge.publish("/lidar", bytes([index]))
    bridge.publish("/battery", b"reading")
    bridge.publish("/motion_events", b"first")
    bridge.publish("/motion_events", b"second")
    with pytest.raises(CoreBridgeError, match="event queue is full"):
        bridge.publish("/motion_events", b"overflow")

    for topic, payload in (
        ("/lidar", b"c"), ("/battery", b"reading"), ("/motion_events", b"first"),
        ("/lidar", b"more"), ("/motion_events", b"second"),
    ):
        actual, _, frame = bridge._next_frame()
        assert (actual, frame) == (topic, payload)
        if topic == "/lidar":
            bridge.publish("/lidar", b"more")
    assert bridge.drop_counts() == {"/lidar": 99, "/battery": 0, "/motion_events": 1}


def test_battery_stop_clears_its_pending_frames_and_fences_the_previous_generation(buffered_bridge):
    bridge = buffered_bridge
    plugin = M20BatteryPlugin(SimpleNamespace(robot=None, core=bridge, native=None), {}, "test")
    topic = "/test/state/battery"
    plugin._publisher = bridge.create_publisher(object, topic, 10)
    plugin._state = "running"
    bridge.create_publisher(object, "/imu", 10)
    bridge.publish(topic, b"in flight")
    _, old_generation, _ = bridge._next_frame()
    bridge.publish(topic, b"pending")
    bridge.publish("/imu", b"imu reading")
    assert plugin.dispatch("stop", {}) == {"state": "idle"}
    assert bridge.drop_counts()[topic] == 1
    assert plugin.dispatch("start", {})["state"] == "running"
    bridge.publish(topic, b"new reading")
    actual, _, payload = bridge._next_frame()
    assert (actual, payload) == ("/imu", b"imu reading")
    actual, generation, payload = bridge._next_frame()
    assert (actual, payload) == (topic, b"new reading") and generation != old_generation
    bridge.request.assert_called_with("fence", topic, generation)


@pytest.mark.parametrize("error", ["Core DDS worker did not respond", "Core DDS worker exited"])
def test_failed_battery_confirmation_does_not_report_idle_or_restart(buffered_bridge, error):
    bridge = buffered_bridge
    plugin = M20BatteryPlugin(SimpleNamespace(robot=None, core=bridge, native=None), {}, "test")
    plugin._publisher = bridge.create_publisher(object, "/test/state/battery", 10)
    plugin._state = "running"
    bridge.request.side_effect = CoreBridgeError(error)
    assert plugin.dispatch("stop", {}) == {"state": "stop_unconfirmed", "error": error}
    assert plugin.dispatch("start", {})["state"] == "stop_unconfirmed"
    plugin._receive(SimpleNamespace(data=[]))
    assert plugin._monitor.sample_count == 1


def test_command_timeout_leaves_the_data_path_open_and_discards_late_reply(buffered_bridge):
    bridge = buffered_bridge
    bridge.create_publisher(object, "/imu", 10)
    bridge.request = CoreBridge.request.__get__(bridge)
    bridge._lock = Lock()
    bridge._awaiting_response = False
    bridge._commands = Mock()
    bridge._commands.poll.side_effect = [False, False, True, True]
    bridge._commands.recv.side_effect = [(True, None), (True, 3)]
    with pytest.raises(CoreBridgeError, match="did not respond"):
        bridge.request("fence", "/battery", 1)
    with pytest.raises(CoreBridgeError, match="did not respond"):
        bridge.request("count", "/imu")
    assert bridge._commands.send.call_count == 1
    bridge.publish("/imu", b"sample")
    assert bridge._next_frame() == ("/imu", 0, b"sample")
    assert bridge.request("count", "/imu") == 3
