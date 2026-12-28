"""A3 `odom` card: the leg-odometry stream (motus.odom/1) and its wiring in device.py.

The stream tests need no ROS: `leg_odometry.LegOdometryStream` takes plain objects
with the fields of nav_msgs/Odometry. The reader checks mirror ActuCore's `navi`
card (actucore/plugins/navi/odom.py), which consumes this card — the spec is a
document, so each side tests against it.
"""

import importlib
import json
import math
import sys
import time
import types

import pytest

from common import odom as odom_format

AXES = ("vx", "vy", "vz", "wx", "wy", "wz")
# Any plausible wall-clock time, well after a boot-relative counter.
WALL_CLOCK_MS = 1_800_000_000_000


def _vector(x, y, z):
    return types.SimpleNamespace(x=x, y=y, z=z)


def make_msg(vx=0.0, vy=0.0, vz=0.0, wx=0.0, wy=0.0, wz=0.0,
             x=0.0, y=0.0, z=0.0, yaw_deg=0.0, stamp_ms=0,
             frame_id="odom", child_frame_id="base_link"):
    """One nav_msgs/Odometry-shaped message. `vx`/`vy` are in the odometry frame,
    as the real node publishes them; `yaw_deg` is the robot's heading in that frame."""
    half = math.radians(yaw_deg) / 2
    stamp = types.SimpleNamespace(sec=int(stamp_ms // 1000),
                                  nanosec=int((stamp_ms % 1000) * 1e6))
    return types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id=frame_id, stamp=stamp),
        child_frame_id=child_frame_id,
        twist=types.SimpleNamespace(twist=types.SimpleNamespace(
            linear=_vector(vx, vy, vz), angular=_vector(wx, wy, wz))),
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=_vector(x, y, z),
            orientation=types.SimpleNamespace(w=math.cos(half), x=0.0, y=0.0,
                                              z=math.sin(half)))))


def _stream(**config):
    module = importlib.import_module("agibot.A3.leg_odometry")
    return module.LegOdometryStream(config)


@pytest.fixture
def stream():
    return _stream(enabled=True, rate_hz=10)


class TestDeclaration:
    def test_interface_passes_the_shared_validator(self, stream):
        interface = odom_format.parse_interface(stream.interface)
        assert interface.provides == ("vx", "vy", "wz")
        assert interface.frame == odom_format.BODY_FRAME
        assert interface.rate_hz == 10
        assert interface.pose_drift == "unbounded"

    def test_interface_declares_receipt_time_stamps(self, stream):
        # Every sample is stamped when it arrives here, and the declaration says
        # so: navi requires `timing` and drops a declaration without it.
        assert stream.interface["timing"] == {"stamp_source": "received"}
        assert odom_format.parse_interface(stream.interface).timing == {"stamp_source": "received"}

    @pytest.mark.parametrize("config, expected", [
        ({}, 10.0), ({"rate_hz": 0}, 10.0), ({"rate_hz": -5}, 10.0),
        ({"rate_hz": True}, 10.0),
        ({"rate_hz": 500}, 10.0), ({"rate_hz": float("inf")}, 10.0),
        ({"rate_hz": float("nan")}, 10.0), ({"rate_hz": "fast"}, 10.0),
        ({"rate_hz": 20}, 20.0), ({"rate_hz": 50}, 50.0)])
    def test_rate_hz_falls_back_to_10(self, config, expected):
        assert _stream(**config).rate_hz == expected

    def test_stream_is_off_unless_enabled(self):
        assert _stream().enabled is False


class TestSample:
    def test_twist_is_the_window_mean(self, stream):
        stream.collect(make_msg(vx=0.3, wz=0.1))
        stream.collect(make_msg(vx=0.5, wz=0.3))
        sample = stream.sample()
        assert odom_format.axis(sample, "vx") == pytest.approx(0.4)
        assert odom_format.axis(sample, "wz") == pytest.approx(0.2)
        assert sample["vendor"]["samples"] == 2

    def test_buffer_stays_bounded_when_nothing_drains_it(self, stream):
        # Without a publish timer nothing calls sample(), so the vendor's
        # stream must not accumulate for the life of the process.
        buffered = importlib.import_module("agibot.A3.leg_odometry").MAX_BUFFERED
        for index in range(buffered + 10):
            stream.collect(make_msg(vx=index))
        sample = stream.sample()
        assert sample["vendor"]["samples"] == buffered
        assert odom_format.axis(sample, "vx") == pytest.approx(
            sum(range(10, buffered + 10)) / buffered)

    def test_message_without_a_frame_name_is_rejected_not_raised(self, stream):
        # Every other malformed reading returns False from inside the ROS
        # callback; a missing frame name must not raise out of it.
        msg = make_msg()
        del msg.child_frame_id
        assert stream.collect(msg) is False
        assert stream.sample() is None

    def test_unverified_axes_are_null_not_zero(self, stream):
        # The robot's node fills vz/wx/wy too; they are not declared until
        # measured on the robot, so they must not be passed on as numbers.
        stream.collect(make_msg(vx=0.2, vz=0.9, wx=0.5, wy=-0.4))
        sample = stream.sample()
        assert sample["twist"] == [0.2, 0.0, None, None, None, 0.0]
        for axis in ("vz", "wx", "wy"):
            assert odom_format.axis(sample, axis) is None

    @pytest.mark.parametrize("yaw_deg", [0, 90, 180, -90])
    def test_pose_comes_from_the_newest_reading(self, stream, yaw_deg):
        stream.collect(make_msg(x=0.0, yaw_deg=0))
        stream.collect(make_msg(x=1.25, y=-0.5, z=0.02, yaw_deg=yaw_deg))
        pose = stream.sample()["pose"]
        assert (pose["x"], pose["y"], pose["z"]) == (1.25, -0.5, 0.02)
        assert pose["yaw"] == pytest.approx(math.radians(yaw_deg))

    def test_twist_is_rotated_from_the_odometry_frame_by_each_readings_yaw(self, stream):
        # The node states its twist in the odometry frame. A robot facing +y and
        # moving along +y, then facing -x and moving along -x, is walking straight
        # forward both times.
        stream.collect(make_msg(vx=0.0, vy=0.3, yaw_deg=90))
        stream.collect(make_msg(vx=-0.3, vy=0.0, yaw_deg=180))
        sample = stream.sample()
        assert odom_format.axis(sample, "vx") == pytest.approx(0.3)
        assert odom_format.axis(sample, "vy") == pytest.approx(0.0)
        assert sample["vendor"]["twist_odom"] == [-0.3, 0.0, 0.0]
        assert sample["pose"]["yaw"] == pytest.approx(math.pi)

    def test_rotation_holds_when_the_heading_crosses_180_degrees(self, stream):
        # Each reading is rotated by its own yaw, so the ±180° seam in the
        # reported heading cannot split one straight walk into two directions.
        for yaw_deg in (179.0, -179.5):
            stream.collect(make_msg(vx=math.cos(math.radians(yaw_deg)),
                                    vy=math.sin(math.radians(yaw_deg)), yaw_deg=yaw_deg))
        sample = stream.sample()
        assert odom_format.axis(sample, "vx") == pytest.approx(1.0)
        assert odom_format.axis(sample, "vy") == pytest.approx(0.0)

    def test_measured_forward_walk_reports_forward_not_sideways(self, stream):
        """The robot measurement of 2026-12-18: a straight walk whose velocity
        integral in the odometry frame equalled its position change."""
        yaw_deg = math.degrees(math.atan2(-2.471, -1.221))
        seconds, readings = 43.7, 419
        for i in range(readings):
            walked = i / (readings - 1)
            stream.collect(make_msg(vx=-1.221 / seconds, vy=-2.471 / seconds, yaw_deg=yaw_deg,
                                    x=-1.226 * walked, y=-2.469 * walked))
        sample = stream.sample()
        assert odom_format.axis(sample, "vx") == pytest.approx(2.756 / seconds, rel=1e-3)
        assert odom_format.axis(sample, "vy") == pytest.approx(0.0, abs=1e-6)
        pose = sample["pose"]
        assert math.hypot(pose["x"], pose["y"]) == pytest.approx(2.756, rel=1e-3)

    def test_no_reading_means_no_sample(self, stream):
        assert stream.sample() is None
        stream.collect(make_msg())
        assert stream.sample() is not None
        assert stream.sample() is None

    def test_last_sample_is_kept_for_a_direct_call(self, stream):
        assert stream.last_sample() is None
        stream.collect(make_msg(vx=0.3))
        sample = stream.sample()
        assert stream.last_sample() is sample

    def test_stats_count_published_samples_and_age_the_newest(self, stream):
        assert stream.stats() == {"samples": 0, "last_sample_ago_ms": None}
        stream.collect(make_msg())
        stream.sample()
        stats = stream.stats()
        assert stats["samples"] == 1
        assert isinstance(stats["last_sample_ago_ms"], int)
        assert stats["last_sample_ago_ms"] >= 0
        assert stream.sample() is None
        assert stream.stats()["samples"] == 1

    def test_sample_age_never_reads_negative_on_a_fast_robot_clock(self, stream, monkeypatch):
        # The robot's clock here runs 1.5 s ahead of ours. Ageing by that stamp
        # would read a sample from the future; the receipt stamp does not.
        host_ms = WALL_CLOCK_MS
        monkeypatch.setattr(time, "time", lambda: host_ms / 1000)
        stream.collect(make_msg(stamp_ms=host_ms + 1500))
        sample = stream.sample()
        assert sample["stamp_ms"] == host_ms
        assert sample["vendor"]["stamp_source"] == "received"
        assert sample["vendor"]["stamp_skew_ms"] == -1500
        monkeypatch.setattr(time, "time", lambda: (host_ms + 400) / 1000)
        assert odom_format.is_fresh(sample, host_ms + 400, max_age_ms=500)
        assert stream.stats()["last_sample_ago_ms"] == 400

    def test_vendor_names_the_source_and_the_pose_names_the_frames(self, stream):
        # The pose is in the node's odometry frame, not the twist's body frame;
        # its frame names are stated once, with the pose.
        stream.collect(make_msg(frame_id="odom", child_frame_id="pelvis"))
        sample = stream.sample()
        assert sample["vendor"]["source"] == "/legged_odometry_node/legged_odometry"
        assert (sample["pose"]["frame_id"], sample["pose"]["child_frame_id"]) == ("odom", "pelvis")
        assert "frame_id" not in sample["vendor"] and "yaw" not in sample["vendor"]

    def test_disabled_stream_records_nothing(self):
        stream = _stream(enabled=False)
        assert stream.collect(make_msg(vx=0.3)) is False
        assert stream.sample() is None


class TestRejects:
    def test_zero_orientation(self, stream):
        msg = make_msg()
        msg.pose.pose.orientation = _vector(0.0, 0.0, 0.0)
        msg.pose.pose.orientation.w = 0.0
        assert stream.collect(msg) is False
        assert stream.sample() is None

    def test_non_finite_value(self, stream):
        msg = make_msg()
        msg.twist.twist.linear.x = float("nan")
        assert stream.collect(msg) is False
        assert stream.sample() is None

    def test_message_without_the_expected_fields(self, stream):
        assert stream.collect(object()) is False
        assert stream.collect(types.SimpleNamespace(twist=types.SimpleNamespace())) is False


class TestStampResolution:
    """stamp_ms is the arrival time of the newest reading; the robot's own stamp
    is only measured, as tianyi2.0/loco_state.py does."""

    def test_sample_is_stamped_at_receipt_not_with_the_robot_clock(self, stream):
        measured_ms = int(time.time() * 1000) - 20
        before = int(time.time() * 1000)
        stream.collect(make_msg(stamp_ms=measured_ms))
        after = int(time.time() * 1000)
        sample = stream.sample()
        assert before <= sample["stamp_ms"] <= after
        assert sample["stamp_ms"] != measured_ms
        assert sample["vendor"]["stamp_source"] == "received"
        assert 0 <= sample["vendor"]["stamp_skew_ms"] < 5000

    def test_delayed_reading_is_stamped_when_it_arrives(self, stream):
        # The accepted cost of receipt time: a reading delayed in transport
        # reads as new. It is still never read as old or from the future.
        measured_ms = int(time.time() * 1000) - 300
        before = int(time.time() * 1000)
        stream.collect(make_msg(stamp_ms=measured_ms))
        sample = stream.sample()
        assert before <= sample["stamp_ms"]
        assert sample["vendor"]["stamp_skew_ms"] >= 300

    @pytest.mark.parametrize("robot_stamp_ms", [WALL_CLOCK_MS + 3_600_000, WALL_CLOCK_MS - 3_600_000])
    def test_robot_clock_far_off_changes_nothing_but_the_reported_skew(self, stream, robot_stamp_ms):
        before = int(time.time() * 1000)
        stream.collect(make_msg(stamp_ms=robot_stamp_ms))
        after = int(time.time() * 1000)
        sample = stream.sample()
        assert before <= sample["stamp_ms"] <= after
        assert sample["vendor"]["stamp_source"] == "received"
        assert sample["vendor"]["stamp_skew_ms"] == pytest.approx(
            sample["stamp_ms"] - robot_stamp_ms, abs=1)

    @pytest.mark.parametrize("robot_stamp_ms", [5000, 0])
    def test_boot_relative_robot_stamp_is_reported_as_not_a_wall_clock(self, stream, robot_stamp_ms):
        # A stamp since power-on is not a wall clock; the shared helper's reason
        # for using the arrival time is passed on as it is.
        stream.collect(make_msg(stamp_ms=robot_stamp_ms))
        vendor = stream.sample()["vendor"]
        assert vendor["stamp_source"] == "received"
        assert "not a wall clock" in vendor["stamp_reason"]

    def test_provenance_comes_from_the_shared_helper(self, stream):
        # README_dev.md: stamp_ms comes from resolve_stamp_ms and its provenance
        # is in vendor. The robot clock is measured, never quoted.
        stream.collect(make_msg(stamp_ms=int(time.time() * 1000) - 20))
        vendor = stream.sample()["vendor"]
        assert vendor["stamp_source"] == "received"
        assert "not quoted" in vendor["stamp_reason"]
        assert 0 <= vendor["stamp_skew_ms"] < 5000


class TestNaviContract:
    """What ActuCore's navi card checks before it uses a sample."""

    @staticmethod
    def navi_axis(sample, name):
        if sample.get("schema") != "motus.odom/1" or sample.get("frame") != "body":
            return None
        return (sample.get("twist") or [])[AXES.index(name)]

    def test_sample_travels_as_json_and_carries_the_three_axes(self, stream):
        stream.collect(make_msg(vx=0.3, vy=-0.1, wz=0.2))
        sample = json.loads(json.dumps(stream.sample(), allow_nan=False))
        for axis, value in (("vx", 0.3), ("vy", -0.1), ("wz", 0.2)):
            assert self.navi_axis(sample, axis) == pytest.approx(value)
        assert self.navi_axis(sample, "vz") is None

    def test_interface_declares_the_timing_navi_requires(self, stream):
        # navi's `_adopt_odom_interface` does not treat `timing` as optional: a
        # declaration without it is reported invalid and dropped with `provides`
        # and `rate_hz`. Receipt time is what the samples carry, so declaring
        # `received` is both true and accepted; `robot` would get samples from
        # a robot clock ahead of navi's dropped.
        assert stream.interface["timing"] == {"stamp_source": "received"}
        assert odom_format.parse_interface(stream.interface).timing == {"stamp_source": "received"}

    def test_interface_declares_the_axes_navi_reads(self, stream):
        # navi's `interface_provides(info, name)`: the schema and the provides list.
        interface = stream.interface
        assert interface["schema"] == "motus.odom/1"
        assert isinstance(interface["rate_hz"], (int, float)) and interface["rate_hz"] > 0
        for axis in ("vx", "vy", "wz"):
            assert axis in interface["provides"]
        for axis in ("vz", "wx", "wy"):
            assert axis not in interface["provides"]


class TestWiring:
    """The card as device.py builds it: declaration, registration and the publish path."""

    @pytest.fixture
    def harness(self):
        return importlib.import_module("test_device")

    def build(self, harness, enabled=True):
        config = json.loads(json.dumps(harness.BASE_CONFIG))
        config["plugins"] = dict(harness.FULL_PLUGINS)
        if not enabled:
            config["plugins"].pop("odom")
        plugins, _ = harness.build_bundle_plugins(config)
        return plugins

    def test_card_declares_the_state_odom_stream(self, harness):
        tool = self.build(harness)["odom"].get_tool()
        assert tool["name"] == "odom"
        assert tool["type"] == "sensor"
        assert tool["topic_out"][0]["topic"].endswith("/state/odom")
        assert tool["topic_out"][0]["format"] == "state/odom"
        assert "10Hz" in tool["description"]

    def test_description_names_the_configured_rate(self, harness):
        config = json.loads(json.dumps(harness.BASE_CONFIG))
        config["plugins"] = dict(harness.FULL_PLUGINS, odom={"enabled": True, "rate_hz": 20})
        plugins, _ = harness.build_bundle_plugins(config)
        assert "20Hz" in plugins["odom"].get_tool()["description"]

    def test_info_returns_the_declaration_and_start_stop_only_report_state(self, harness):
        card = self.build(harness)["odom"]
        assert card.dispatch("start", {}) == {"state": "running"}
        assert card.dispatch("stop", {}) == {"state": "idle"}
        info = card.dispatch("info", {})
        assert info["state"] == "running"
        assert odom_format.parse_interface(info["odom_interface"]).provides == ("vx", "vy", "wz")
        assert info["topic_out"][0]["format"] == "state/odom"
        assert info["samples"] == 0
        assert info["last_sample_ago_ms"] is None
        assert "frame=body" in info["odom_measured"]

    def test_card_reports_unavailable_when_the_subscription_could_not_be_created(self, harness, monkeypatch):
        # Without nav_msgs no subscription exists, so no sample will ever
        # arrive; the card says why instead of reporting running.
        for name in ("nav_msgs", "nav_msgs.msg"):
            monkeypatch.setitem(sys.modules, name, None)
        card = self.build(harness)["odom"]
        info = card.dispatch("info", {})
        assert info["state"] == "unavailable"
        assert info["topic_out"] == card.stream and "nav_msgs" in info["reason"]
        assert card.dispatch("start", {})["state"] == "unavailable"
        assert card.dispatch("stop", {}) == {"state": "idle"}

    def test_card_reports_unavailable_without_a_publish_timer(self, harness, monkeypatch):
        # Nothing would drain the buffer, so no sample would ever be published.
        monkeypatch.delattr(harness.FakeNode, "create_timer")
        card = self.build(harness)["odom"]
        info = card.dispatch("info", {})
        assert info["state"] == "unavailable" and "定时器" in info["reason"]

    @pytest.mark.parametrize("scale, accepted",
                             [(0.94, False), (0.95, True), (1.04, True), (1.06, False)])
    def test_stream_and_loco_share_one_orientation_envelope(self, stream, harness, scale, accepted):
        # The loco card's turn confirmation reads the same orientation through
        # LocoOdometry.from_odometry; both take the envelope from one helper.
        msg = make_msg(yaw_deg=30, stamp_ms=WALL_CLOCK_MS)
        q = msg.pose.pose.orientation
        q.w, q.x, q.y, q.z = q.w * scale, q.x * scale, q.y * scale, q.z * scale
        assert stream.collect(msg) is accepted
        sample = stream.sample()
        loco = harness.device.LocoOdometry.from_odometry(msg, WALL_CLOCK_MS * 1_000_000)
        if not accepted:
            assert sample is None and loco is None
            return
        assert math.degrees(sample["pose"]["yaw"]) == pytest.approx(30)
        assert loco.yaw_deg == pytest.approx(30)

    def test_readings_reach_the_topic_once_per_timer_tick(self, harness):
        card = self.build(harness)["odom"]
        nodes = card.nodes
        now = lambda: types.SimpleNamespace(nanoseconds=int(time.time() * 1e9))
        nodes.robot.get_clock = lambda: types.SimpleNamespace(now=now)
        publisher = nodes._odom_pub
        assert publisher is not None and publisher.topic.endswith("/state/odom")

        nodes._on_loco_odometry(make_msg(vx=0.3, wz=0.1))
        nodes._on_loco_odometry(make_msg(vx=0.5, wz=0.1))
        assert publisher.published == []
        assert card.dispatch("odom", {})["odom"] is None
        timer = next(t for t in nodes.robot.timers if t.callback == nodes._publish_odom)
        assert timer is nodes._odom_timer
        assert timer.period == pytest.approx(0.1)

        timer.callback()
        assert len(publisher.published) == 1
        sample = json.loads(publisher.published[0].data)
        assert odom_format.axis(sample, "vx") == pytest.approx(0.4)
        assert card.dispatch("odom", {})["odom"]["vendor"]["samples"] == 2
        info = card.dispatch("info", {})
        assert info["samples"] == 1
        assert info["last_sample_ago_ms"] >= 0

        timer.callback()
        assert len(publisher.published) == 1

    def test_disabled_card_has_no_publisher(self, harness):
        plugins = self.build(harness, enabled=False)
        assert "odom" not in plugins
        nodes = plugins["imu"].nodes
        assert nodes._odom_pub is None
        assert nodes.leg_odom.collect(make_msg()) is False

    def test_odom_alone_still_subscribes_and_publishes(self, harness):
        # The subscription exists when either card is on, and with loco off
        # nothing parses the stream for turn confirmation.
        config = json.loads(json.dumps(harness.BASE_CONFIG))
        config["plugins"] = {"odom": {"enabled": True}}
        plugins, _ = harness.build_bundle_plugins(config)
        nodes = plugins["odom"].nodes
        assert any(topic.endswith("/legged_odometry_node/legged_odometry")
                   for topic, _callback in nodes.robot.subscriptions)
        nodes.robot.get_clock = lambda: types.SimpleNamespace(
            nanoseconds=int(time.time() * 1e9))

        nodes._on_loco_odometry(make_msg(vx=0.3))
        assert nodes.loco_odometry is None
        nodes._odom_timer.callback()
        sample = json.loads(nodes._odom_pub.published[0].data)
        assert odom_format.axis(sample, "vx") == pytest.approx(0.3)
