"""Exercise the optional S10 pose input with the production motion callbacks."""
import json
import math
import sys
import time
from types import SimpleNamespace as NS

import pytest

from test_s10_monitor_runtime import pro_bundle, s10_ros
from test_s10_monitor_runtime import pro_entrypoint, pro_rpc


def last(nodes, key):
    return json.loads(nodes.publishers[key].messages[-1].data)


def imu():
    return {
        "header": {"stamp": {"sec": 1797482840, "nanosec": 616000000}},
        "orientation": {"w": math.sqrt(.5), "x": 0., "y": 0., "z": math.sqrt(.5)},
        "linear_acceleration": {"x": 0., "y": .1, "z": 9.8},
        "angular_velocity": {"x": .01, "y": .02, "z": -.03},
    }


def speed():
    return {"data": {"vel_x": -.2, "vel_y": .07, "vel_yaw": -.03, "height": .56,
                     "motion_state": {"state": 17}, "gait_state": {"gait": 4097}}}


LIO = "/LIO_ODOM"
FAST = "/LIO_ODOM_HIGH_FREQUENCY"
TYPE = "nav_msgs/msg/Odometry"


def pose(ms, xyz=(0., 0., 0.), yaw=0., frame="odom", child="base_link"):
    stamp = NS(sec=1795000000 + ms // 1000, nanosec=ms % 1000 * 1000000)
    rot = NS(w=math.cos(yaw/2), x=0., y=0., z=math.sin(yaw/2))
    data = NS(position=NS(**dict(zip("xyz", xyz))), orientation=rot)
    return NS(header=NS(frame_id=frame, stamp=stamp), child_frame_id=child,
              pose=NS(pose=data, covariance=[0.] * 36))


@pytest.fixture
def rig(pro_bundle, monkeypatch):
    nodes = pro_bundle.nodes
    node = nodes.robot
    headers = {LIO: [TYPE], FAST: [TYPE], "/ODOM": [TYPE],
               "/map_pose": [TYPE], "/s10_pro/state/odom": [TYPE]}
    pubs = {name: [NS(endpoint_gid=[i])] for i, name in enumerate(headers)}
    monkeypatch.setitem(sys.modules, "nav_msgs.msg", NS(Odometry=object))
    node.get_topic_names_and_types = lambda: list(headers.items())
    before = dict(node.subscriptions)
    # Exercise subscription selection synchronously on a separate stub node.
    reader = type(node)("s10_display_odometry", node.context)
    reader.get_publishers_info_by_topic = lambda topic: pubs[topic]
    def scan():
        nodes._display_pose.discover(reader, list(headers.items()), nodes._sensor_qos)
    scan()
    assert set(reader.subscriptions) == {LIO, FAST}
    handles = dict(reader.subscriptions)
    scan()
    assert handles == reader.subscriptions
    assert node.subscriptions == before
    now = 0
    monkeypatch.setattr(pro_bundle.device.time, "monotonic", lambda: 100. + now / 1000)
    monkeypatch.setattr(pro_bundle.device.time, "time", lambda: 1795000000. + now / 1000)

    def send(ms, msg=None, topic=LIO, motion=None, inertial=False):
        nonlocal now
        now = ms
        if msg is not None:
            reader.subscriptions[topic](msg)
        if inertial:
            node.subscriptions["/IMU"](imu())
        node.subscriptions["/MOTION_INFO"](speed() if motion is None else motion)
        snapshot = last(nodes, "odom_state")
        json.dumps(snapshot, allow_nan=False)
        assert len(snapshot) == 22 and last(nodes, "odom")["pose"] is None
        assert not set(snapshot).intersection(last(nodes, "odom")["vendor"])
        return snapshot
    return NS(nodes=nodes, bundle=pro_bundle.bundle, pubs=pubs, scan=scan, reader=reader, send=send, graph=headers)


def test_map_localization_alone_does_not_start_a_reader(pro_bundle, monkeypatch):
    nodes = pro_bundle.nodes
    reader = nodes._display_pose
    graph = [("/ODOM", [TYPE])]
    # Reject the topic before any worker, publisher lookup or DDS subscription.
    def unexpected(*args, **kwargs):
        pytest.fail("map localization must not be used for display odometry")

    monkeypatch.setattr("display_odometry.threading", NS(Thread=unexpected))
    node = NS(context=object(), get_publishers_info_by_topic=unexpected,
              create_subscription=unexpected)
    reader.observe(node, graph, nodes._sensor_qos)
    reader.discover(node, graph, nodes._sensor_qos)
    assert not reader._handles and not reader._publishers
    assert reader._thread is None
    nodes.robot.subscriptions["/MOTION_INFO"](speed())
    assert last(nodes, "odom")["twist"] == [-.2, .07, None, None, None, -.03]
    snapshot = last(nodes, "odom_state")
    assert snapshot["position"] is snapshot["length"] is snapshot["pose_source"] is None
    assert snapshot["source"] == "s10_motion_info" and not snapshot["available"]
    assert odom_info(pro_bundle)["state"] == "running"


@pytest.mark.parametrize("topic", [LIO, FAST])
def test_measured_pose_and_displacement_follow_tianyi(rig, topic):
    a = rig.send(0, pose(0, (1., 2., 0.), 3.1), topic, inertial=True)
    assert a["position"] is a["rpy"] is a["pose_source"] is None
    assert a["imu"]["euler_angle"][2] == pytest.approx(math.pi/2)
    sample = speed()
    sample["data"]["remain_mile"] = 99
    b = rig.send(100, pose(100, (1.3, 2.4, 0.), -3.1), topic, motion=sample)
    assert b["available"] and b["position"] == [1.3, 2.4, 0.]
    assert b["pose_source"] == topic and b["frame_id"] == "odom"
    assert b["rpy"] == pytest.approx([0., 0., -3.1])
    assert b["imu"]["euler_angle"][2] == pytest.approx(math.pi/2)
    assert b["length"] == pytest.approx(.5)
    assert b["errors"] == {} and "length" not in b["unavailable_fields"]
    assert b["source"] == "s10_motion_info+lio_xy_estimate"
    assert b["sample_timestamps_ms"]["length"] == b["sample_timestamps_ms"]["pose"]
    displacement = b["displacement"]
    assert set(displacement) == {"stamp_ms", "frame_id", "origin", "translation", "distance", "yaw"}
    assert displacement["origin"]["position"] == dict(x=1., y=2., z=0.)
    assert displacement["origin"]["stamp_ms"] == 1795000000000
    assert displacement["stamp_ms"] == b["sample_timestamps_ms"]["pose"]
    assert displacement["translation"] == pytest.approx(dict(x=.3, y=.4, z=0.))
    assert displacement["distance"] == pytest.approx(.5)
    assert displacement["yaw"] == pytest.approx(2*math.pi-6.2)
    c = rig.send(200, pose(200, (1., 2., 0.), 3.1), topic)
    assert c["displacement"]["distance"] == 0.
    assert c["length"] == pytest.approx(1.)
    d = rig.send(210, motion={"data": {"vel_x": 0.}})
    assert not d["available"] and d["position"] == c["position"] and "speed" in d["errors"]


@pytest.mark.parametrize("bad", ["map", "child", "unknown", "empty", "nan", "q", "cov", "stamp",
                                 "past", "future", "jump", "malformed", "yaw", "clock_reset"])
def test_invalid_input_cannot_leak_previous_pose_or_break_cards(rig, bad):
    rig.send(0, pose(0))
    assert rig.send(100, pose(100))["available"]
    msg = pose(200)
    if bad == "map":
        msg.header.frame_id = "map"
    elif bad == "child":
        msg.child_frame_id = "lidar"
    elif bad == "unknown":
        msg.header.frame_id = "camera_init"
    elif bad == "empty":
        msg.child_frame_id = ""
    elif bad == "nan":
        msg.pose.pose.position.x = math.nan
    elif bad == "q":
        msg.pose.pose.orientation.w = 0.
    elif bad == "cov":
        msg.pose.covariance[0] = -1.
    elif bad == "stamp":
        msg.header.stamp.nanosec = 1000000000
    elif bad == "past":
        msg.header.stamp.sec -= 3
    elif bad == "future":
        msg.header.stamp.sec += 3
    elif bad == "jump":
        msg.pose.pose.position.x = 30.
    elif bad == "yaw":
        msg = pose(200, yaw=math.pi)
    elif bad == "clock_reset":
        msg = pose(50)
    else:
        msg = object()
    data = rig.send(200, msg, inertial=True)
    assert not data["available"] and data["position"] is data["displacement"] is None
    assert data["pose_source"] is data["rpy"] is None and "pose" in data["errors"]
    assert data["imu"]["euler_angle"][2] == pytest.approx(math.pi/2)
    assert last(rig.nodes, "loco_state") == speed()["data"]
    assert last(rig.nodes, "imu")["angular_velocity"]["z"] == -.03


def test_frozen_frames_and_reacquisition(rig):
    rig.send(0, pose(0))
    rig.send(100, pose(100))
    assert rig.send(320, pose(100))["available"]
    stale = rig.send(650, pose(100))
    assert not stale["available"] and stale["position"] is stale["rpy"] is None
    rig.send(700, pose(700, (20., 0., 0.)))
    fresh = rig.send(800, pose(800, (20.1, 0., 0.)))
    assert fresh["displacement"]["distance"] == pytest.approx(.1)
    assert fresh["displacement"]["origin"]["position"]["x"] == 20.


def test_discovery_distinguishes_first_publisher_from_replacement(rig):
    assert rig.send(0)["errors"]["pose"] == "waiting_for_odometry_frame_pose"
    rig.send(50, pose(50))
    assert rig.send(150, pose(150))["available"]
    rig.pubs[LIO] = [NS(endpoint_gid=[88])]
    rig.scan()
    assert rig.send(170)["errors"]["pose"] == "odometry_publisher_changed"
    assert not rig.send(200, pose(200))["available"]
    assert rig.send(300, pose(300))["available"]


def test_duplicate_writer_failover_and_type_change(rig):
    rig.send(0, pose(0))
    rig.send(100, pose(100))
    rig.send(110, pose(110, (9., 0., 0.)), FAST)
    assert rig.send(210, pose(210, (9.1, 0., 0.)), FAST)["pose_source"] == LIO
    rig.pubs[LIO].append(NS(endpoint_gid=[99]))
    rig.scan()
    data = rig.send(220, pose(220))
    assert data["pose_source"] == FAST and data["displacement"]["distance"] < .2
    rig.graph[FAST] = ["std_msgs/msg/String"]
    rig.scan()
    assert rig.send(240)["position"] is None
    rig.pubs[LIO] = [NS(endpoint_gid=[88])]
    rig.scan()
    assert not rig.send(250, pose(250))["available"]
    assert rig.send(350, pose(350))["available"]


def test_optional_graph_failure_leaves_old_topics_active(rig):
    def fail(_):
        raise RuntimeError("DDS query unavailable")
    rig.reader.get_publishers_info_by_topic = fail
    rig.scan()
    sample = rig.send(200, pose(200), inertial=True)
    assert not sample["available"] and sample["rpy"] is None
    assert sample["imu"]["euler_angle"][2] == pytest.approx(math.pi/2)
    assert last(rig.nodes, "odom")["twist"][0] == -.2


def test_pose_reader_failure_is_local_to_display(rig, monkeypatch):
    def fail(now, robot_ms):
        raise RuntimeError("test reader failure")
    monkeypatch.setattr(rig.nodes._display_pose, "read", fail)
    sample = rig.send(100, pose(100), inertial=True)
    assert sample["errors"]["pose"] == "odometry_reader_unavailable"
    assert sample["position"] is None and sample["rpy"] is None
    assert sample["imu"]["euler_angle"][2] == pytest.approx(math.pi/2)
    assert last(rig.nodes, "odom")["twist"] == [-.2, .07, None, None, None, -.03]


@pytest.mark.parametrize("step_ms", [-250, 250])
def test_shared_clock_step_starts_new_segment_without_counting_jump(rig, monkeypatch, step_ms):
    rig.send(0, pose(0))
    rig.send(100, pose(100, (.1, 0., 0.)))
    original = time.time
    monkeypatch.setattr(time, "time", lambda: original() + step_ms / 1000)
    first = rig.send(200, pose(200 + step_ms, (.2, 0., 0.)))
    assert not first["available"] and first["length"] == pytest.approx(.1)
    sample = rig.send(300, pose(300 + step_ms, (.3, 0., 0.)))
    assert sample["available"]
    assert sample["displacement"]["origin"]["position"]["x"] == .2
    assert sample["displacement"]["distance"] == pytest.approx(.1)
    assert sample["length"] == pytest.approx(.2)


def test_high_rate_source_limits_work_not_legacy_publishers(rig):
    for i in range(200):
        q = rig.send(5*i, pose(5*i, (.001*i, 0., 0.)), FAST)
    assert q["available"] and .19 < q["displacement"]["distance"] <= .20
    assert len(rig.nodes.publishers["odom"].messages) == 200
    assert len(rig.nodes.publishers["loco_state"].messages) == 200


def test_round_trip_measures_path_independently_of_speed_and_preview(rig):
    assert rig.send(0, pose(0))["length"] is None
    for i in range(1, 61):
        x = min(i, 60-i) / 10
        q = rig.send(100*i, pose(100*i, (x, 0., 0.)))
        assert q["length"] == pytest.approx(i / 10)
        assert rig.send(100*i+10)["length"] == q["length"]
    assert q["displacement"]["distance"] == 0.
    assert q["length"] == pytest.approx(6.)


def test_xy_deadband_preserves_slow_progress_and_ignores_rotation_and_z(rig):
    rig.send(0, pose(0))
    for i in range(1, 21):
        q = rig.send(50*i, pose(50*i, (.006*(-1)**i, .003, .04*(i % 2)), .1*i))
        assert q["length"] == 0. and "length" not in q["unavailable_fields"]
    for i in range(1, 21):
        t = 1000+50*i
        q = rig.send(t, pose(t, (.005*i, 0., 0.), 2.))
    assert q["length"] == pytest.approx(.1)


def test_repeated_samples_gaps_jumps_and_new_publishers_keep_total(rig):
    rig.send(0, pose(0))
    assert rig.send(100, pose(100, (.1, 0., 0.)))["length"] == pytest.approx(.1)
    assert rig.send(200, pose(100, (.3, 0., 0.)))["length"] == pytest.approx(.1)
    for q in [rig.send(700, inertial=True), rig.send(750, pose(750, (40., 0., 0.)))]:
        assert q["length"] == pytest.approx(.1)
        assert q["errors"]["length"] == "stale_lio_mileage"
        assert q["sample_timestamps_ms"]["length"] == 1795000000100
    assert rig.send(850, pose(850, (40.2, 0., 0.)))["length"] == pytest.approx(.3)
    jump = rig.send(950, pose(950))
    assert jump["length"] == pytest.approx(.3)
    assert "length" in jump["errors"] and jump["position"] is None
    assert rig.send(1050, pose(1050, (.2, 0., 0.)))["length"] == pytest.approx(.5)
    rig.pubs[LIO] = [NS(endpoint_gid=[87])]
    rig.scan()
    rig.send(1100, pose(1100, (14., 0., 0.)))
    assert rig.send(1200, pose(1200, (14., .1, 0.)))["length"] == pytest.approx(.6)


def test_two_lio_topics_do_not_double_count_or_bridge_offsets(rig):
    for i in range(6):
        rig.send(100*i, pose(100*i, (.1*i, 0., 0.)))
        q = rig.send(100*i+10, pose(100*i+10, (100.+.1*i, 0., 0.)), FAST)
    assert q["length"] == pytest.approx(.5) and q["pose_source"] == LIO
    rig.pubs[LIO] = []
    rig.scan()
    q = rig.send(610, pose(610, (100.6, 0., 0.)), FAST)
    assert q["length"] == pytest.approx(.6) and q["pose_source"] == FAST
    rig.pubs[FAST] = []
    rig.scan()
    q = rig.send(750)
    assert "/ODOM" not in rig.reader.subscriptions
    assert q["position"] is q["pose_source"] is None
    assert q["length"] == pytest.approx(.6)
    assert q["errors"]["length"] == "stale_lio_mileage"


def test_mileage_save_leaves_snapshot_lock_free(rig):
    meter = rig.nodes._display_pose
    rig.send(0, pose(0))
    rig.send(100, pose(100, (.1, 0., 0.)))
    writes = []

    def save(total):
        writes.append((total, meter._lock.locked()))

    meter._checkpoint(NS(ready=True, save=save))
    assert writes == [(.1, False)]


def test_mileage_file_restart_lock_and_corruption(rig, monkeypatch, tmp_path):
    from display_odometry import _MileageFile
    file = tmp_path / "robot" / "counter.json"
    monkeypatch.setenv("S10_LIO_MILEAGE_FILE", str(file))
    a, b = _MileageFile(), _MileageFile()
    try:
        assert a.load() == 0.
        a.save(14.25)
        with pytest.raises(BlockingIOError):
            b.load()
    finally:
        b.close()
        a.close()
    restored = _MileageFile()
    try:
        rig.nodes._display_pose._checkpoint(restored, load=True)
        rig.send(0, pose(0, (50., 0., 0.)))
        q = rig.send(100, pose(100, (50.1, 0., 0.)))
        assert q["length"] == pytest.approx(14.35)
        assert q["displacement"]["distance"] == pytest.approx(.1)
    finally:
        restored.close()
    for bad in ('{', '{"version":1,"length_m":-1}', '{"version":1,"length_m":NaN}',
                '{"version":1,"length_m":true}', '{"version":2,"length_m":8}'):
        file.write_text(bad)
        store = _MileageFile()
        try:
            rig.nodes._display_pose._checkpoint(store, load=True)
            q = rig.send(120)
            assert q["available"] and q["length"] is None
            assert q["errors"]["length"] == "lio_mileage_storage_unavailable"
            assert q["errors"]["storage"] == "lio_mileage_storage_unavailable"
            assert q["source"] == "s10_motion_info+lio_pose"
            rig.nodes._display_pose._checkpoint(store)
            assert file.read_text() == bad
        finally:
            store.close()


def test_locked_counter_is_never_overwritten(rig, monkeypatch, tmp_path):
    from display_odometry import _MileageFile
    file = tmp_path / "counter.json"
    monkeypatch.setenv("S10_LIO_MILEAGE_FILE", str(file))
    owner, other = _MileageFile(), _MileageFile()
    meter = rig.nodes._display_pose
    try:
        owner.load()
        owner.save(14.25)
        meter._checkpoint(other, load=True)
        rig.send(0, pose(0))
        sample = rig.send(100, pose(100, (.1, 0., 0.)))
        assert sample["length"] is None
        assert sample["errors"]["storage"] == "lio_mileage_storage_unavailable"
        meter._checkpoint(other)
        assert json.loads(file.read_text())["length_m"] == 14.25
    finally:
        other.close()
        owner.close()


@pytest.mark.parametrize("restart_reader", [False, True])
def test_failed_checkpoint_keeps_total_and_retries(rig, monkeypatch, tmp_path, restart_reader):
    from display_odometry import _MileageFile
    file = tmp_path / "counter.json"
    monkeypatch.setenv("S10_LIO_MILEAGE_FILE", str(file))
    store = _MileageFile()

    def fail(*args):
        raise OSError("full disk")

    try:
        meter = rig.nodes._display_pose
        meter._checkpoint(store, load=True)
        rig.send(0, pose(0))
        rig.send(100, pose(100, (.1, 0., 0.)))
        meter._checkpoint(store)
        rig.send(200, pose(200, (.2, 0., 0.)))
        with monkeypatch.context() as mp:
            mp.setattr("os.replace", fail)
            meter._checkpoint(store)
            q = rig.send(300, pose(300, (.3, 0., 0.)), inertial=True)
            assert q["length"] == pytest.approx(.3)
            assert q["sample_timestamps_ms"]["length"] == q["sample_timestamps_ms"]["pose"]
            assert q["errors"] == {"storage": "lio_mileage_save_failed"}
            assert q["available"] and q["imu"]["available"] and q["position"] == [.3, 0., 0.]
            assert odom_info(rig)["state"] == "running"
            assert last(rig.nodes, "odom")["twist"][0] == -.2
            assert json.loads(file.read_text())["length_m"] == pytest.approx(.1)
            assert not list(tmp_path.glob(".lio_mileage.*"))
        if restart_reader:
            store.close()
            store = _MileageFile()
            meter._checkpoint(store, load=True)
        assert meter.storage_error == "lio_mileage_save_failed"
        meter._checkpoint(store)
        assert json.loads(file.read_text())["length_m"] == pytest.approx(.3)
        recovered = rig.send(400, pose(400, (.4, 0., 0.)))
        assert "storage" not in recovered["errors"] and meter.storage_error is None
        assert recovered["length"] == pytest.approx(.4)
    finally:
        store.close()


def test_first_save_failure_and_pose_gap_keep_in_memory_total(rig, monkeypatch, tmp_path):
    from display_odometry import _MileageFile
    file = tmp_path / "counter.json"
    monkeypatch.setenv("S10_LIO_MILEAGE_FILE", str(file))
    store = _MileageFile()
    meter = rig.nodes._display_pose

    def fail(*args):
        raise OSError("disk full")

    try:
        meter._checkpoint(store, load=True)
        with monkeypatch.context() as mp:
            mp.setattr("os.replace", fail)
            meter._checkpoint(store)
        rig.send(0, pose(0))
        q = rig.send(100, pose(100, (.1, 0., 0.)))
        assert q["length"] == pytest.approx(.1) and not file.exists()
        stale = rig.send(800)
        assert stale["length"] == q["length"]
        assert stale["errors"]["storage"] == "lio_mileage_save_failed"
        assert stale["errors"]["length"] == "stale_lio_mileage"
        meter._checkpoint(store)
        assert json.loads(file.read_text())["length_m"] == pytest.approx(.1)
        after = rig.send(850)
        assert "storage" not in after["errors"] and after["length"] == q["length"]
    finally:
        store.close()


def stamped_speed(ms):
    data = speed()
    data["header"] = {"stamp": {
        "sec": 1795000000 + ms // 1000, "nanosec": ms % 1000 * 1000000}}
    return data


def native_pose(ms, x=0., y=0., yaw=0.):
    return pose(ms, (x, y, 0.), yaw, frame="map", child="")


@pytest.mark.parametrize("topic", [LIO, FAST])
@pytest.mark.parametrize("offset", [148838, -123456, 735, 0])
def test_native_frame_uses_motion_clock_and_board_display_time(rig, topic, offset):
    rig.send(0, motion=stamped_speed(offset))
    a = rig.send(50, native_pose(offset+15, 1., 2.), topic, motion=stamped_speed(offset+50))
    assert a["position"] is None
    b = rig.send(150, native_pose(offset+115, 1.3, 2.4, .1), topic,
                 motion=stamped_speed(offset+150))
    assert b["available"] and b["position"] == [1.3, 2.4, 0.]
    assert b["frame_id"] == b["displacement"]["frame_id"] == "map"
    assert b["child_frame_id"] == "" and b["unavailable_fields"] == ["mode", "body_height"]
    assert b["pose_source"] == topic and b["rpy"][2] == pytest.approx(.1)
    assert b["length"] == pytest.approx(.5)
    assert b["timestamp_ms"] == 1795000000150
    assert set(b["sample_timestamps_ms"].values()) == {1795000000150}
    assert b["displacement"]["origin"]["stamp_ms"] == 1795000000050
    assert b["displacement"]["stamp_ms"] == b["sample_timestamps_ms"]["pose"]
    assert last(rig.nodes, "odom")["pose"] is None
    assert last(rig.nodes, "odom")["frame"] == "body"
    c = rig.send(250, native_pose(offset+215, 1., 2.), topic, motion=stamped_speed(offset+250))
    assert c["displacement"]["distance"] == 0. and c["length"] == pytest.approx(1.)


@pytest.mark.parametrize("topic,frame,child", [
    (LIO, "map", "base_link"), (LIO, "map", "lidar"), (FAST, "map", "/"),
    (LIO, "odom", ""), (FAST, "camera_init", "")])
def test_native_exception_does_not_admit_other_frames(rig, topic, frame, child):
    for t in (0, 100, 200):
        q = rig.send(t, pose(t, (.001*t, 0., 0.), frame=frame, child=child),
                     topic, motion=stamped_speed(t))
    assert q["position"] is q["length"] is None
    assert q["errors"]["pose"] == "unexpected_odometry_frame"


@pytest.mark.parametrize("skew", [-1000, 1000, -149000])
def test_native_stamp_must_match_independent_motion_source(rig, skew):
    for t in (0, 100, 200):
        q = rig.send(t, native_pose(149000+t+skew), motion=stamped_speed(149000+t))
    assert q["position"] is q["length"] is None
    assert q["errors"]["pose"] == "invalid_or_stale_odometry_stamp"


def test_native_without_clock_or_with_frozen_clock_drops_skewed_stream(rig):
    for t in (0, 100):
        q = rig.send(t, native_pose(149000+t))
    assert q["length"] is None
    rig.send(200, motion=stamped_speed(149200))
    for t in (300, 400):
        q = rig.send(t, native_pose(149000+t), motion=stamped_speed(149200))
    assert q["length"] == 0.
    q = rig.send(800, native_pose(149800), motion=stamped_speed(149200))
    assert q["position"] is None and q["length"] == 0.
    assert q["errors"]["length"] == "stale_lio_mileage"
    assert q["errors"]["speed"] == "frozen_motion_stamp"
    assert q["sample_timestamps_ms"]["speed"] == 1795000000200
    assert last(rig.nodes, "odom")["twist"][0] == -.2


def test_native_clock_reset_reanchors_without_adding_the_gap(rig):
    rig.send(0, motion=stamped_speed(149000))
    for t in (100, 200):
        q = rig.send(t, native_pose(149000+t, t/1000), motion=stamped_speed(149000+t))
    assert q["length"] == pytest.approx(.1)
    q = rig.send(300, native_pose(149200, 30.), motion=stamped_speed(149300))
    assert q["position"][0] == .2 and q["length"] == pytest.approx(.1)
    assert rig.send(400, motion=stamped_speed(400))["position"] is None
    for t in (500, 600):
        q = rig.send(t, native_pose(t, 50.+t/1000), motion=stamped_speed(t))
    assert q["displacement"]["distance"] == pytest.approx(.1)
    assert q["length"] == pytest.approx(.2)
    lost = rig.send(1200, motion=stamped_speed(1200))
    assert lost["length"] == pytest.approx(.2)
    assert lost["errors"]["length"] == "stale_lio_mileage"


def test_native_lio_never_counts_both_rates(rig):
    rig.send(0, motion=stamped_speed(149000))
    for i in range(1, 8):
        t = 100*i
        rig.send(t, native_pose(149000+t, .1*i), LIO, motion=stamped_speed(149000+t))
        q = rig.send(t+5, native_pose(149005+t, 20.+.1*i), FAST, motion=stamped_speed(149005+t))
    assert q["pose_source"] == LIO and q["length"] == pytest.approx(.6)
    assert q["position"][0] == pytest.approx(.7)
    assert q["displacement"]["distance"] == pytest.approx(.6)


@pytest.mark.parametrize("vx,vy,wz,status", [
    (-.00676, -.03735, -.01127, "stationary"),  # observed S10 standing bias
    (.030, .040, .0, "moving"),
    (.0, .0, -.020, "moving"),
    (.0, .0, .019, "stationary"),
])
def test_preview_keeps_original_speed_and_classifies_s10_bias(rig, vx, vy, wz, status):
    motion = stamped_speed(750)
    motion["data"].update(vel_x=vx, vel_y=vy, vel_yaw=wz)
    view = rig.send(0, motion=motion)
    packet = last(rig.nodes, "odom")
    assert view["motion_status"] == status
    assert view["velocity"] == [vx, vy, None] and view["yaw_speed"] == wz
    assert packet["twist"] == [vx, vy, None, None, None, wz]
    assert view["timestamp_ms"] == view["sample_timestamps_ms"]["speed"] == 1795000000000
    assert packet["stamp_ms"] == 1795000000750
    assert view["body_height"] is None and rig.nodes.body_height_m == .56


def test_preview_distinguishes_pose_loss_from_chassis_attitude(rig):
    rig.send(0, motion=stamped_speed(149000))
    rig.send(50, native_pose(149040), motion=stamped_speed(149050))
    q = rig.send(100, native_pose(149090, .03), motion=stamped_speed(149100), inertial=True)
    assert list(q["sample_timestamps_ms"]) == ["pose", "speed", "imu", "length"]
    assert q["errors"] == {} and q["available"]
    assert q["mode"] is q["body_height"] is None
    assert q["unavailable_fields"] == ["mode", "body_height"]
    assert q["imu"]["availibilityBitMap"] == 519
    assert "uptime_ms" not in q["imu"]
    assert q["rpy"] == [0., 0., 0.] and q["imu"]["euler_angle"][2] == pytest.approx(math.pi/2)
    stamp = q["sample_timestamps_ms"]["length"]
    q = rig.send(680, motion=stamped_speed(149680), inertial=True)
    assert not q["available"] and q["imu"]["available"]
    assert all(q[k] is None for k in ("position", "rpy", "pose_source", "frame_id",
                                      "child_frame_id", "displacement"))
    assert list(q["sample_timestamps_ms"]) == ["speed", "imu", "length"]
    assert q["length"] == pytest.approx(.03)
    assert q["sample_timestamps_ms"]["length"] == stamp
    assert q["unavailable_fields"] == ["mode", "body_height"]
    assert set(q["errors"]) == {"pose", "length"}
    assert q["imu"]["euler_angle"][2] == pytest.approx(math.pi/2)


OUTPUTS = [{"topic": "/test/state/odom", "format": "state/odom"},
           {"topic": "/test/state/odometry", "format": "data/json"}]


def odom_info(rig):
    return rig.bundle.dispatch("odom", {"action": "info"})


def test_velocity_health_is_independent_of_optional_pose(rig):
    rig.nodes.robot.count_publishers = lambda topic: 2 if topic == "/MOTION_INFO" else 1
    q = rig.send(0)
    info = odom_info(rig)
    interface = info["odom_interface"]
    assert interface["topic"] == OUTPUTS[0]["topic"]
    assert interface["pose_drift"] == "none"
    assert info["state"] == "running" and info["velocity_available"]
    assert not info["pose_available"] and not info["available"] and not q["available"]
    assert last(rig.nodes, "odom")["twist"][0] == -.2
    status = rig.nodes.stream_status()["odom_state"]
    assert status["motion_source"] == "/MOTION_INFO"
    assert status["pose_source"] is None and status["pose_reason"] == q["errors"]["pose"]
    rig.send(50, pose(50), LIO)
    rig.send(100, pose(100), LIO)
    info = odom_info(rig)
    assert info["state"] == "running" and info["pose_available"] and info["available"]
    assert info["odom_interface"] == interface
    assert last(rig.nodes, "odom")["pose"] is None
    assert last(rig.nodes, "odom_state")["pose_source"] == LIO
    status = rig.nodes.stream_status()["odom_state"]
    assert status["pose_source"] == LIO and status["pose_reason"] is None
    assert status["motion_publishers"] == 2 and status["pose_publishers"] == 1
    rig.send(750)
    info = odom_info(rig)
    assert info["state"] == "running" and not info["pose_available"]
    assert info["odom_interface"] == interface
    assert rig.nodes.stream_status()["odom_state"]["pose_reason"] == "stale_odometry_pose"


def test_invalid_speed_does_not_imply_a_pose_failure(rig):
    rig.send(0, pose(0))
    invalid = speed()
    del invalid["data"]["vel_x"]
    rig.send(50, pose(50), motion=invalid)
    info = odom_info(rig)
    assert info["state"] == "waiting" and not info["velocity_available"]
    assert not info["available"] and info["pose_available"]
    assert info["errors"]["speed"] == "missing_or_invalid_measured_speed"


@pytest.mark.parametrize("with_pose", [False, True])
def test_motion_snapshot_rate_is_independent_of_pose_updates(rig, with_pose):
    for ms in range(0, 551, 50):
        sample = pose(ms) if with_pose and ms % 100 == 0 else None
        rig.send(ms, sample)
    rates = odom_info(rig)["sampling"]
    assert rates["pose_speed_hz"] == 20.
    assert rates["pose_hz"] == (10. if with_pose else 0.)
    assert rates["length_hz"] == rates["pose_hz"]
    assert len(rig.nodes.publishers["odom"].messages) == 12
    assert len(rig.nodes.publishers["odom_state"].messages) == 12


def test_timeout_notice_once_per_motion_info_outage(rig, monkeypatch):
    messages = rig.nodes.publishers["odom_state"].messages
    for cycle, ms in enumerate((0, 3000), start=1):
        fresh = rig.send(ms)
        assert fresh["v"] == -.2 and odom_info(rig)["velocity_available"]
        assert len(messages) == 2 * cycle - 1
        start = time.monotonic()
        with monkeypatch.context() as mp:
            elapsed = .5
            mp.setattr(time, "monotonic", lambda: start + elapsed)
            rig.nodes._publish_odom_state()
            assert len(messages) == 2 * cycle - 1
            for elapsed in (1., 1.5, 2., 2.5):
                # Reading info neither consumes the notice nor rearms it.
                info = odom_info(rig)
                assert info["errors"]["speed"] == "stale_motion_info"
                assert info["last_sample_ago_ms"] == elapsed * 1000
                rig.nodes._publish_odom_state()
                assert len(messages) == 2 * cycle
        stale = last(rig.nodes, "odom_state")
        assert stale["v"] is None and stale["errors"]["speed"] == "stale_motion_info"
        assert stale["timestamp_ms"] == fresh["timestamp_ms"]
        assert len(rig.nodes.publishers["odom"].messages) == cycle


def test_snapshot_lifecycle_and_health(rig, monkeypatch):
    initial = odom_info(rig)
    assert initial["state"] == "waiting" and initial["samples"] == 0
    assert not initial["available"] and initial["last_sample_ago_ms"] is None
    for _ in range(3):
        rig.nodes._publish_odom_state()
    assert not rig.nodes.publishers["odom_state"].messages
    assert not rig.nodes.publishers["odom"].messages
    for i in range(5):
        ms = i * 50
        expected = rig.send(ms, pose(ms, (.05*i, 0., 0.)), inertial=True)
    info = odom_info(rig)
    assert info["topic_out"] == OUTPUTS
    assert info["available"] and info["samples"] == 5 and info["state"] == "running"
    assert info["last_sample_ago_ms"] == 0
    assert info["odom_interface"]["provides"] == ["vx", "vy", "wz"]
    assert info["sampling"]["pose_speed_hz"] == pytest.approx(20.)
    assert info["sampling"]["imu_hz"] == pytest.approx(20.)
    assert info["sampling"]["length_hz"] == pytest.approx(20.)
    assert info["sampling"]["transport"] == "ros2"
    assert len(rig.nodes.publishers["odom_state"].messages) == 5
    monkeypatch.setattr(time, "monotonic", lambda: 100.47)
    view = odom_info(rig)
    assert view["available"]
    assert view["errors"]["imu"] == "stale_chassis_imu"
    monkeypatch.setattr(time, "monotonic", lambda: 100.86)
    rig.nodes._publish_odom_state()
    stale = last(rig.nodes, "odom_state")
    assert not stale["available"] and stale["velocity"] == [None]*3
    assert stale["displacement"] is stale["rpy"] is stale["position"] is None
    assert stale["motion_status"] == "unknown" and stale["v"] is stale["w"] is None
    assert stale["length"] == expected["length"]
    assert stale["sample_timestamps_ms"] == expected["sample_timestamps_ms"]
    assert stale["timestamp_ms"] == expected["timestamp_ms"]
    assert set(stale["errors"]) == {"speed", "pose", "length", "imu"}
    assert len(rig.nodes.publishers["odom_state"].messages) == 6
    assert len(rig.nodes.publishers["odom"].messages) == 5
    info = odom_info(rig)
    assert info["state"] == "waiting" and not info["velocity_available"]
    assert info["samples"] == 5 and info["last_sample_ago_ms"] == 660
    assert info["sampling"]["pose_speed_hz"] == 0.
    assert not info["available"] and info["errors"] == stale["errors"]


@pytest.mark.parametrize("silent", [False, True])
def test_short_lio_gap_resets_origin_without_gap_mileage(rig, silent):
    rig.send(0, pose(0, (1., 0., 0.)))
    first = rig.send(100, pose(100, (1.1, 0., 0.)))
    if not silent:
        stale = rig.send(680)
        assert not stale["available"]
        assert stale["errors"]["length"] == "stale_lio_mileage"
    back = rig.send(770, pose(770, (1.2, 0., 0.)))
    assert not back["available"] and back["position"] is None
    q = rig.send(870, pose(870, (1.3, 0., 0.)))
    assert q["displacement"]["origin"] != first["displacement"]["origin"]
    assert q["displacement"]["origin"]["position"]["x"] == 1.2
    assert q["displacement"]["distance"] == pytest.approx(.1)
    assert q["length"] == pytest.approx(.2)
    assert "length" not in q["errors"] and q["available"]


@pytest.mark.parametrize("reason", ["long", "publisher", "yaw", "clock", "frame", "jump"])
def test_gap_does_not_bridge_segments(rig, reason):
    rig.send(0, pose(0))
    rig.send(100, pose(100, (.1, 0., 0.)))
    rig.send(680)
    if reason == "publisher":
        rig.pubs[LIO] = [NS(endpoint_gid=[90])]
        rig.scan()
    t = 2400 if reason == "long" else 760
    skew = -330 if reason == "clock" else 0
    frame = "lio_odom" if reason == "frame" else "odom"
    yaw = .6 if reason == "yaw" else 0.
    x = 1.0 if reason == "jump" else .2
    rig.send(t, pose(t+skew, (x, 0., 0.), yaw, frame))
    q = rig.send(t+100, pose(t+100+skew, (x+.1, 0., 0.), yaw, frame))
    assert q["available"] and q["length"] == pytest.approx(.2)
    assert q["displacement"]["origin"]["position"]["x"] == x
    assert q["displacement"]["distance"] == pytest.approx(.1)


def test_native_lio_gap_resets_origin_with_live_motion_clock(rig):
    offset = 156600
    rig.send(0, motion=stamped_speed(offset))
    def send(ms, x):
        return rig.send(ms, native_pose(offset+ms, x), FAST, motion=stamped_speed(offset+ms))
    send(50, 1.)
    a = send(150, 1.1)
    for t in range(200, 801, 50):
        stale = rig.send(t, motion=stamped_speed(offset+t))
    assert not stale["available"] and stale["length"] == pytest.approx(.1)
    assert stale["sample_timestamps_ms"]["length"] == a["sample_timestamps_ms"]["length"]
    assert not send(850, 1.2)["available"]
    b = send(950, 1.3)
    assert b["displacement"]["origin"]["position"]["x"] == 1.2
    assert b["displacement"]["distance"] == pytest.approx(.1)
    assert b["length"] == pytest.approx(.2) and b["child_frame_id"] == ""


def test_odom_retains_original_card_layout(pro_rpc):
    tools = pro_rpc("tools/list", {})["result"]["tools"]
    card, = (t for t in tools if t["name"] == "odom")
    assert card["type"] == "sensor" and not card["multiInstance"]
    assert card["inputSchema"] == {"type": "object", "properties": {}}
    assert card["topic_out"] == OUTPUTS


def test_odom_interface_is_stable_while_velocity_timestamps_keep_their_source(rig):
    from common.odom import parse_interface
    initial = parse_interface(odom_info(rig)["odom_interface"])
    assert initial.timing == {"stamp_source": "received"}
    assert initial.rate_hz == 20 and initial.provides == ("vx", "vy", "wz")
    for ms, msg, source, stamp in [(0, stamped_speed(15), "robot", 15),
                                   (50, stamped_speed(149050), "received", 50),
                                   (100, speed(), "received", 100),
                                   (150, stamped_speed(140), "robot", 140)]:
        rig.send(ms, motion=msg)
        port = last(rig.nodes, "odom")
        assert odom_info(rig)["odom_interface"] == initial.raw
        assert port["vendor"]["stamp_source"] == source
        assert port["stamp_ms"] == 1795000000000 + stamp
        assert port["pose"] is None


def test_reader_warning_limit_survives_retries(rig, capsys, monkeypatch):
    meter = rig.nodes._display_pose
    for sec in (0, 2, 4, 58, 60, 62):
        monkeypatch.setattr(time, "monotonic", lambda: float(sec))
        meter._warn_unavailable("display odometry", RuntimeError())
    meter._warn_unavailable("LIO mileage", OSError())
    logs = capsys.readouterr().out
    assert logs.count("display odometry unavailable") == 2
    assert logs.count("LIO mileage unavailable") == 1


@pytest.mark.parametrize("failure", ["serialize", "queue_full"])
def test_odom_bridge_rejection_does_not_count_as_published(pro_bundle, monkeypatch, failure):
    import queue
    import threading

    from deep_robotics.s10_pro.domain_bridge import CoreBridge, _BridgePublisher
    from std_msgs.msg import String

    nodes = pro_bundle.nodes
    lane = "odom_state"
    bridge = CoreBridge("")
    messages = queue.Queue(maxsize=1)
    bridge._queues[lane] = messages
    bridge._queue_locks[lane] = threading.Lock()
    bridge._latest_only[lane] = True
    bridge._processes[lane] = NS(is_alive=lambda: True)
    bridge._counts[lane] = bridge._dropped[lane] = 0

    def serialize(message):
        if failure == "serialize":
            raise ValueError("serialization")
        return message.data

    def reject(item):
        raise queue.Full

    pub = _BridgePublisher(bridge, lane, nodes.topics[lane]["topic"], String, serialize)
    monkeypatch.setitem(nodes.publishers, lane, pub)
    monkeypatch.setattr(nodes.bridge, "stats", bridge.stats)
    with monkeypatch.context() as mp:
        if failure == "queue_full":
            mp.setattr(messages, "put_nowait", reject)
        nodes.robot.subscriptions["/MOTION_INFO"](speed())

    assert nodes.odom_output_error == "odom_publish_failed: bridge_rejected"
    stats = nodes.stream_status()[lane]
    assert stats["dropped"] == 1
    assert stats["bridge_errors"] + stats["bridge_dropped"] == 1
    assert stats["published"] == stats["bridge_enqueued"] == 0
    assert len(nodes.publishers["odom"].messages) == 1

    failure = None
    nodes.robot.subscriptions["/MOTION_INFO"](speed())
    assert nodes.odom_output_error is None
    stats = nodes.stream_status()[lane]
    assert stats["published"] == stats["bridge_enqueued"] == messages.qsize() == 1


@pytest.mark.parametrize("stage", ["snapshot", "publish"])
def test_secondary_output_failure_is_reported_and_recovers(stage, pro_bundle, pro_rpc,
                                                           monkeypatch, capsys):
    nodes = pro_bundle.nodes

    def fail(*args):
        raise RuntimeError("private payload")

    def info():
        reply = pro_rpc("tools/call", {"name": "odom", "arguments": {"action": "info"}})
        return json.loads(reply["result"]["content"][0]["text"])

    nodes.robot.subscriptions["/IMU"](imu())
    with monkeypatch.context() as mp:
        if stage == "snapshot":
            mp.setattr(nodes._odom_telemetry, "motion", fail)
        else:
            mp.setattr(nodes.publishers["odom_state"], "publish", fail)
        for sec in (0, 1, 59, 60):
            mp.setattr(time, "monotonic", lambda: float(sec))
            nodes.robot.subscriptions["/MOTION_INFO"](speed())

    error = f"odom_{stage}_failed: RuntimeError"
    logs = capsys.readouterr().out
    assert logs.count(error) == 2 and "private payload" not in logs
    status = info()
    assert status["state"] == "error" and not status["available"]
    assert status["errors"]["output"] == error
    assert status["topic_out"] == OUTPUTS
    stats = nodes.stream_status()
    assert stats["odom"]["received"] == stats["odom"]["published"] == 4
    assert stats["odom_state"]["received"] == stats["odom_state"]["dropped"] == 4
    assert last(nodes, "imu")["angular_velocity"]["z"] == -.03
    assert last(nodes, "loco_state") == speed()["data"]
    assert len(nodes.publishers["odom"].messages) == 4
    assert last(nodes, "odom")["twist"] == [-.2, .07, None, None, None, -.03]
    nodes.robot.subscriptions["/MOTION_INFO"](speed())
    assert "output" not in info()["errors"]
    sample = last(nodes, "odom_state")
    assert len(sample) == 22 and sample["v"] == -.2 and sample["length"] is None


def test_timer_does_not_clear_output_error(rig, monkeypatch):
    rig.send(0, pose(0))
    monkeypatch.setattr(time, "monotonic", lambda: 101.)

    def fail():
        raise ValueError()

    with monkeypatch.context() as mp:
        mp.setattr(rig.nodes._odom_telemetry, "timeout_snapshot", fail)
        rig.nodes._publish_odom_state()
    rig.nodes._publish_odom_state()
    assert not last(rig.nodes, "odom_state")["available"]
    assert odom_info(rig)["errors"]["output"] == "odom_snapshot_failed: ValueError"
    rig.send(1100)
    assert "output" not in odom_info(rig)["errors"]


def test_publisher_init_failure_only_advertises_original_port(s10_ros, monkeypatch, capsys):
    device, ros2 = s10_ros
    create = device.CoreBridge.create_publisher

    def create_publisher(self, lane, *args, **kwargs):
        if lane == "odom_state":
            raise OSError("private payload")
        return create(self, lane, *args, **kwargs)

    monkeypatch.setattr(device.CoreBridge, "create_publisher", create_publisher)
    cameras = {k: "rtsp://example/" + k for k in device.CAMERA_LANES}
    nodes = device.S10Nodes({"camera_rtsp": cameras, "media_workers": True}, "test", ros2)
    try:
        sensor = device.S10StatePlugin(NS(start=lambda: None), nodes)
        assert "odom_state" not in nodes.topics and "odom_state" not in nodes.publishers
        card = next(t for t in sensor.get_tools() if t["name"] == "odom")
        assert card["topic_out"] == OUTPUTS[:1]
        for action in ("start", "stop", "info"):
            result = sensor.dispatch(action, {"_tool_name": "odom"})
            assert result["topic_out"] == OUTPUTS[:1]
        assert result["state"] == "error" and not result["available"]
        assert result["errors"]["output"] == "odom_publisher_init_failed: OSError"
        logs = capsys.readouterr().out
        assert logs.count(result["errors"]["output"]) == 1 and "private payload" not in logs
        nodes.robot.subscriptions["/IMU"](imu())
        nodes.robot.subscriptions["/MOTION_INFO"](speed())
        assert last(nodes, "imu")["angular_velocity"]["z"] == -.03
        assert last(nodes, "odom")["twist"] == [-.2, .07, None, None, None, -.03]
        assert last(nodes, "loco_state") == speed()["data"]
    finally:
        nodes.close()


def test_empty_odom_call_reports_the_same_interface_as_info(pro_bundle):
    result = pro_bundle.bundle.dispatch("odom", {})
    assert result == odom_info(pro_bundle)
    assert result["topic_out"] == OUTPUTS


def test_missing_publisher_keeps_original_odom_available(pro_bundle, monkeypatch):
    nodes = pro_bundle.nodes
    interface = odom_info(pro_bundle)["odom_interface"]
    monkeypatch.delitem(nodes.publishers, "odom_state")
    nodes.robot.subscriptions["/MOTION_INFO"](speed())
    info = odom_info(pro_bundle)
    assert info["topic_out"] == OUTPUTS[:1]
    assert info["odom_interface"] == interface
    assert interface["topic"] == OUTPUTS[0]["topic"]
    assert info["errors"]["output"] == "odom_publisher_unavailable"
    assert info["velocity_available"] and info["state"] == "error"
    assert "speed" not in info["errors"]
    assert last(nodes, "odom")["twist"] == [-.2, .07, None, None, None, -.03]
    assert last(nodes, "loco_state") == speed()["data"]
