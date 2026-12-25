import json
import math

import pytest

from test_s10_monitor_runtime import pro_bundle, pro_entrypoint, pro_rpc, s10_ros

# Complete packet (including both translations) in Tianyi PR #519, 73e58c92.
TIANYI_FIELDS = """schema source_id epoch stamp_ns accel_stamp_ns stamp_source clock_id
camera_frame_id gyro_frame_id accel_frame_id camera_from_gyro camera_from_accel
rotation_source units angular_velocity linear_acceleration camera_from_gyro_translation
camera_from_accel_translation translation_source""".split()

STAMP = 1797825141798123456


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


def sample(ns=STAMP, frame=""):
    msg = imu()
    sec, nsec = divmod(ns, 10**9)
    msg["header"] = {"stamp": {"sec": sec, "nanosec": nsec}, "frame_id": frame}
    return msg


def test_camera_imu_full_packet(pro_bundle):
    nodes = pro_bundle.nodes
    bundle = pro_bundle.bundle
    tools = {t["name"]: t for t in bundle.get_all_tools()}
    assert not {"imu_camera", "camera_imu"} & tools.keys()
    assert "imu_camera" not in nodes.camera_publishers
    assert len(tools["imu"]["topic_out"]) == 2
    assert "imu_state" not in nodes.topics
    assert "imu_state" not in nodes.publishers
    assert "imu_state" not in nodes.stream_status()
    assert nodes.publishers["imu_camera"].queue_settings == {"queue_depth": 40, "latest_only": False}
    assert not nodes.publishers["imu"].queue_settings
    assert "imu_status" not in tools["imu"]
    waiting = bundle.dispatch("imu", {"action": "info"})["imu_status"]
    assert waiting["reason"] == "waiting_for_body_imu"
    assert waiting["input_frame_id"] is None
    nodes.robot.subscriptions["/IMU"](sample())
    packet = last(nodes, "imu_camera")
    assert list(packet) == [*TIANYI_FIELDS, "clock_mapping"]
    assert packet["clock_mapping"] == {"verified": False, "uncertainty_ns": None}
    assert "calibration_id" not in packet
    assert packet["schema"] == "motus.imu/1"
    assert packet["stamp_ns"] == packet["accel_stamp_ns"] == STAMP
    assert packet["stamp_source"] == "measurement" and packet["source_id"] == "/IMU"
    assert packet["clock_id"] == "s10_pro_imu_ros_header"
    assert packet["camera_frame_id"] == "s10_pro_camera_front_optical"
    assert packet["gyro_frame_id"] == packet["accel_frame_id"] == "s10_pro_imu_flu_model"
    assert packet["angular_velocity"] == [.01, .02, -.03]
    assert packet["linear_acceleration"] == [0., .1, 9.8]
    assert packet["units"] == {"angular_velocity": "rad/s", "linear_acceleration": "m/s^2"}
    assert packet["rotation_source"] == "s10_front_flu_model"
    assert packet["translation_source"] == "s10_manual_mount"
    for key in ("gyro", "accel"):
        assert packet["camera_from_" + key] == [[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]]
        assert packet["camera_from_" + key + "_translation"] == [-.03409, -.00957, -.26113]
    assert len(packet["epoch"]) == 32
    result = bundle.dispatch("imu", {"action": "info"})
    assert result["imu_status"]["input_frame_id"] == ""
    assert result["imu_status"]["state"] == "available"
    assert result["imu_status"]["clock_mapping"] == packet["clock_mapping"]
    assert result["imu_status"]["fusion"]["state"] == "unavailable"
    assert "imu_status" not in bundle.dispatch("odom", {"action": "info"})


def test_wire_packet_matches_spatial_telemetry_contract(pro_bundle):
    # Same numeric checks as kuavo5-w/spatial_telemetry.imu_packet, also in
    # single-driver test images where no other vendor's files are installed.
    nodes = pro_bundle.nodes
    nodes.robot.subscriptions["/IMU"](sample())
    packet = last(nodes, "imu_camera")
    for key in ("stamp_ns", "accel_stamp_ns"):
        assert type(packet[key]) is int and packet[key] > 0
    for sensor, vector in (("gyro", "angular_velocity"), ("accel", "linear_acceleration")):
        matrix = packet["camera_from_" + sensor]
        assert len(matrix) == 3
        for xyz in [packet[vector], packet["camera_from_" + sensor + "_translation"], *matrix]:
            assert isinstance(xyz, list) and len(xyz) == 3
            assert all(type(x) in (int, float) and math.isfinite(x) for x in xyz)
        for i, row in enumerate(matrix):
            for j, other in enumerate(matrix):
                dot = sum(x * y for x, y in zip(row, other))
                assert dot == pytest.approx(int(i == j), abs=1e-4)
        (a, b, c), (d, e, f), (g, h, i) = matrix
        det = a * (e*i - f*h) - b * (d*i - f*g) + c * (d*h - e*g)
        assert det == pytest.approx(1., abs=1e-4)


def test_full_rate_imu_order_and_outage_recovery(pro_bundle, monkeypatch):
    nodes = pro_bundle.nodes
    now = 20_000_000_000
    monkeypatch.setattr(pro_bundle.device.time, "monotonic_ns", lambda: now)
    monkeypatch.setattr(pro_bundle.device.time, "monotonic", lambda: now/1e9)
    for i in range(200):
        now += 5_000_000
        nodes.robot.subscriptions["/IMU"](sample(STAMP + i * 5_000_000))
    packets = [json.loads(msg.data) for msg in nodes.publishers["imu_camera"].messages]
    assert [p["stamp_ns"] for p in packets] == [STAMP + i * 5_000_000 for i in range(200)]
    assert len({p["epoch"] for p in packets}) == 1
    legacy = [json.loads(m.data) for m in nodes.publishers["imu_legacy"].messages]
    assert [m["sec"] * 10**9 + m["nanosec"] for m in legacy] == [p["stamp_ns"] for p in packets]
    previews = [json.loads(m.data) for m in nodes.publishers["imu"].messages]
    assert 25 <= len(previews) <= 30
    assert all(b["timestamp_ms"] - a["timestamp_ms"] >= 33 for a, b in zip(previews, previews[1:]))
    assert len(nodes._imu_samples) == 200
    assert nodes._imu_samples[-1][0] == packets[-1]["stamp_ns"]
    assert nodes.camera_imu.status()["max_capture_gap_ns"] == 5_000_000
    now += 510_000_000
    assert nodes.camera_imu.status()["state"] == "unavailable"
    assert nodes.camera_imu.status()["reason"] == "stale_body_imu"
    nodes.robot.subscriptions["/IMU"](sample(3_000_000, "base_link"))
    assert len(nodes.publishers["imu_camera"].messages) == 200
    assert nodes.camera_imu.status()["reason"] == "duplicate_or_reordered_stamp"
    assert last(nodes, "imu")["timestamp_ms"] == 3
    now += 5_000_000
    next_stamp = packets[-1]["stamp_ns"] + 5_000_000
    nodes.robot.subscriptions["/IMU"](sample(next_stamp, "base_link"))
    p = last(nodes, "imu_camera")
    assert len(nodes.publishers["imu_camera"].messages) == 201
    assert p["stamp_ns"] == next_stamp
    assert p["epoch"] != packets[0]["epoch"]
    assert p["gyro_frame_id"] == "base_link"


@pytest.mark.parametrize("missing", [None, "orientation", "angular_velocity", "linear_acceleration"])
def test_odom_uses_body_measurement_between_imu_previews(pro_bundle, monkeypatch, missing):
    nodes = pro_bundle.nodes
    now = 0
    monkeypatch.setattr(pro_bundle.device.time, "monotonic_ns", lambda: now)
    monkeypatch.setattr(pro_bundle.device.time, "monotonic", lambda: now / 1e9)
    monkeypatch.setattr(pro_bundle.device.time, "time", lambda: 1000. + now / 1e9)
    receive = nodes.robot.subscriptions["/IMU"]
    receive(sample())
    now = 5_000_000
    msg = sample(STAMP + now)
    msg["orientation"]["z"] = -math.sqrt(.5)
    msg["angular_velocity"]["z"] = .37
    msg["linear_acceleration"]["x"] = -.62
    if missing:
        msg[missing + "_covariance"] = [-1.] + [0.] * 8
    receive(msg)
    now += 10_000_000
    nodes.robot.subscriptions["/MOTION_INFO"](speed())

    assert len(nodes.publishers["imu"].messages) == 1
    assert last(nodes, "imu")["timestamp_ms"] == STAMP // 1_000_000
    full_axes = missing in (None, "orientation")
    assert last(nodes, "imu_camera")["stamp_ns"] == STAMP + (5_000_000 if full_axes else 0)
    snapshot = last(nodes, "odom_state")
    # The display snapshot timestamps arrival, independently of the measurement clock.
    assert snapshot["sample_timestamps_ms"]["imu"] == 1_000_005
    body = snapshot["imu"]
    if missing == "orientation":
        assert "quaternion" not in body and "euler_angle" not in body
    else:
        assert body["quaternion"] == pytest.approx([math.sqrt(.5), 0., 0., -math.sqrt(.5)])
        assert body["euler_angle"] == pytest.approx([0., 0., -math.pi / 2])
    for key, field in (("angular_velocity", "gyroscope"), ("linear_acceleration", "accelerometer")):
        if key == missing:
            assert field not in body
        else:
            assert body[field] == [msg[key][axis] for axis in "xyz"]


@pytest.mark.parametrize("fault", ["no_stamp", "bad_ns", "zero", "negative", "nan", "inf",
                                  "accel_cov", "gyro_cov", "missing", "bad_frame"])
def test_invalid_measurement_still_reports_preview(pro_bundle, fault):
    nodes = pro_bundle.nodes
    msg = sample()
    if fault == "no_stamp":
        msg.pop("header")
    elif fault == "bad_ns":
        msg["header"]["stamp"]["nanosec"] = 10**9
    elif fault in ("zero", "negative"):
        msg = sample(0 if fault == "zero" else -1)
    elif fault in ("nan", "inf"):
        msg["angular_velocity"]["x"] = float(fault)
    elif fault == "missing":
        del msg["linear_acceleration"]["y"]
    elif fault == "bad_frame":
        msg["header"]["frame_id"] = "unknown_sensor"
    else:
        key = "linear_acceleration" if fault == "accel_cov" else "angular_velocity"
        msg[key + "_covariance"] = [-1.] + [0.] * 8
    nodes.robot.subscriptions["/IMU"](msg)
    assert len(nodes.publishers["imu"].messages) == 1
    assert not nodes.publishers["imu_camera"].messages
    assert nodes.camera_imu.status()["state"] == "unavailable"


@pytest.mark.parametrize("accel_missing,gyro_missing", [
    (False, False), (True, False), (False, True), (True, True),
])
def test_ros_imu_covariance_is_per_quantity(pro_bundle, accel_missing, gyro_missing):
    nodes = pro_bundle.nodes
    msg = sample()
    # An unavailable orientation has no bearing on the two measured vectors.
    msg["orientation_covariance"] = [-1.] + [0.] * 8
    groups = {"linear_acceleration": accel_missing, "angular_velocity": gyro_missing}
    for key, missing in groups.items():
        msg[key + "_covariance"] = [-1. if missing else 0.] + [0.] * 8
    nodes.robot.subscriptions["/IMU"](msg)
    view = last(nodes, "imu")
    for key, missing in groups.items():
        if missing:
            assert key not in view
        else:
            assert view[key] == msg[key]
    assert view["available"] == (not all(groups.values()))
    if all(groups.values()):
        assert view["reason"] == "invalid_upstream_imu"
    if any(groups.values()):
        assert not nodes.publishers["imu_camera"].messages
        assert nodes.camera_imu.status()["reason"] == "invalid_six_axis_sample"
    else:
        assert last(nodes, "imu_camera")["stamp_ns"] == STAMP


def test_unknown_frame_is_reported_and_does_not_block_recovery(pro_bundle):
    nodes, bundle = pro_bundle.nodes, pro_bundle.bundle
    receive = nodes.robot.subscriptions["/IMU"]
    receive(sample(frame="imu_link"))
    status = bundle.dispatch("imu", {"action": "info"})["imu_status"]
    assert status["reason"] == "unsupported_input_frame" and status["input_frame_id"] == "imu_link"
    assert status["rejected_samples"] == 1 and status["epoch"] is None
    assert last(nodes, "imu")["angular_velocity"]["z"] == -.03
    assert not nodes.publishers["imu_camera"].messages
    receive(sample(STAMP + 5_000_000))
    status = bundle.dispatch("imu", {"action": "info"})["imu_status"]
    assert status["state"] == "available" and status["input_frame_id"] == ""
    assert status["rejected_samples"] == 1
    assert last(nodes, "imu_camera")["gyro_frame_id"] == "s10_pro_imu_flu_model"


@pytest.mark.parametrize("late_by_ns", [0, 100_000_000])
def test_discontinuity_and_recovery(pro_bundle, late_by_ns):
    stream = pro_bundle.nodes.camera_imu
    t = 500_000_000
    p = stream.sample(sample(), STAMP, t)
    for delta in [0, -100, 900_000_000]:
        assert stream.sample(sample(), STAMP + delta, t + 5_000_000) is None
    q = stream.sample(sample(), STAMP + 10_000_000, t + 10_000_000)
    assert p["epoch"] == q["epoch"]
    # After 600 ms of silence, a delayed sample must not reset the clock baseline.
    late_stamp = q["stamp_ns"] - late_by_ns
    assert stream.sample(sample(late_stamp), late_stamp, t + 610_000_000) is None
    status = stream.status()
    assert status["reason"] == "duplicate_or_reordered_stamp"
    assert status["epoch"] == q["epoch"]
    assert status["validated_samples"] == 2 and status["rejected_samples"] == 4
    next_stamp = q["stamp_ns"] + 5_000_000
    r = stream.sample(sample(next_stamp), next_stamp, t + 615_000_000)
    assert r["stamp_ns"] == next_stamp
    assert r["epoch"] != p["epoch"]


@pytest.mark.parametrize("stage", ["sample", "encoding", "bridge"])
def test_failure_isolation(pro_bundle, monkeypatch, capsys, stage):
    nodes = pro_bundle.nodes

    def fail(*args):
        raise RuntimeError("injected error")

    now = 0.
    monkeypatch.setattr(pro_bundle.device.time, "monotonic", lambda: now)
    monkeypatch.setattr(pro_bundle.device.time, "monotonic_ns", lambda: int(now * 1e9))
    receive = nodes.robot.subscriptions["/IMU"]
    with monkeypatch.context() as patch:
        if stage == "bridge":
            patch.setattr(nodes.publishers["imu_camera"], "publish", fail)
        elif stage == "sample":
            patch.setattr(nodes.camera_imu, "sample", fail)
        else:
            patch.setattr(nodes.camera_imu, "sample", lambda *args: {"invalid": math.nan})
        for i in range(3):
            now = i * .005
            receive(sample(STAMP + i * 5_000_000))
        error_type = "ValueError" if stage == "encoding" else "RuntimeError"
        log = f"camera IMU {stage} failed: {error_type}"
        assert capsys.readouterr().out.count(log) == 1
        now = 10.
        receive(sample(STAMP + 10_000_000_000))
        assert capsys.readouterr().out.count(log) == 1
    nodes.robot.subscriptions["/MOTION_INFO"](speed())
    assert len(nodes.publishers["imu"].messages) == 2
    assert last(nodes, "imu")["linear_acceleration"]["z"] == 9.8
    assert last(nodes, "odom")["twist"][0] == -.2
    assert nodes.stream_status()["imu_camera"]["dropped"] == 4
    status = nodes.camera_imu.status()
    assert status["reason"] == f"imu_{stage}_error"
    for key in ("sample", "encoding", "bridge"):
        assert status[key + "_failures"] == (4 if key == stage else 0)
    now += .005
    receive(sample(STAMP + 10_005_000_000))
    assert last(nodes, "imu_camera")["stamp_ns"] == STAMP + 10_005_000_000
    assert nodes.camera_imu.status()["state"] == "available"


def test_http_imu_port_order_and_info_diagnostics(pro_rpc):
    cards = pro_rpc("tools/list", {})["result"]["tools"]
    info = next(t for t in cards if t["name"] == "imu")
    assert [p["format"] for p in info["topic_out"]] == ["data/json", "sensor/imu"]
    result = pro_rpc("tools/call", {"name": "imu", "arguments": {"action": "info"}})
    data = json.loads(result["result"]["content"][0]["text"])
    assert data["topic_out"] == info["topic_out"]
    assert "imu_status" not in info
    assert set(data) == {"topic_out", "state", "imu_status"}
    assert data["topic_out"][0]["topic"] == "/test/state/imu"
    assert data["topic_out"][1]["topic"] == "/test/camera/rgbd/imu"
    assert info["topic_out"][1]["name"] == "camera_imu"
    assert info["topic_out"][1]["desc"] == "机身 IMU 六轴数据，供后续视觉惯性里程计开发使用"


def test_fifo_full_and_serialization_failure_are_not_publications(pro_bundle, monkeypatch):
    import queue
    import threading
    from types import SimpleNamespace

    from deep_robotics.s10_pro.domain_bridge import CoreBridge, _BridgePublisher
    from std_msgs.msg import String

    nodes = pro_bundle.nodes
    lane = "imu_camera"
    bridge = CoreBridge("")
    fifo = queue.Queue(maxsize=40)
    bridge._queues[lane] = fifo
    bridge._queue_locks[lane] = threading.Lock()
    bridge._latest_only[lane] = False
    bridge._processes[lane] = SimpleNamespace(is_alive=lambda: True)
    bridge._counts[lane] = bridge._dropped[lane] = 0

    def serialize(message):
        if fail:
            raise ValueError("serialization")
        return message.data

    publisher = _BridgePublisher(bridge, lane, nodes.topics[lane]["topic"], String, serialize)
    monkeypatch.setitem(nodes.publishers, lane, publisher)
    monkeypatch.setattr(nodes.bridge, "stats", bridge.stats)
    now = 0
    monkeypatch.setattr(pro_bundle.device.time, "monotonic_ns", lambda: now)
    monkeypatch.setattr(pro_bundle.device.time, "monotonic", lambda: now / 1e9)
    fail = False
    for i in range(41):
        now = i * 5_000_000
        nodes.robot.subscriptions["/IMU"](sample(STAMP + now))
    stats = nodes.stream_status()[lane]
    assert stats["published"] == stats["bridge_enqueued"] == fifo.qsize() == 40
    assert stats["dropped"] == stats["bridge_dropped"] == 1
    assert nodes.camera_imu.status()["state"] == "unavailable"
    assert [json.loads(fifo.get_nowait()[2])["stamp_ns"] for _ in range(40)] == [
        STAMP + i * 5_000_000 for i in range(40)]
    fail = True
    now += 5_000_000
    nodes.robot.subscriptions["/IMU"](sample(STAMP + now))
    assert nodes.stream_status()[lane]["bridge_errors"] == 1
    assert nodes.camera_imu.status()["reason"] == "imu_bridge_error"
    fail = False
    now += 5_000_000
    nodes.robot.subscriptions["/IMU"](sample(STAMP + now))
    status = pro_bundle.bundle.dispatch("imu", {"action": "info"})["imu_status"]
    assert status["state"] == "available" and status["bridge_failures"] == 2
    assert status["validated_samples"] == 43 and status["rejected_samples"] == 0
    assert status["epoch"] == json.loads(fifo.get_nowait()[2])["epoch"]
    stats = nodes.stream_status()[lane]
    assert (stats["received"], stats["published"], stats["dropped"]) == (43, 41, 2)
    assert len(nodes.publishers["imu"].messages) == 7
    nodes.robot.subscriptions["/MOTION_INFO"](speed())
    assert nodes.body_pose_sample(STAMP + now) == pytest.approx(
        {"height_m": .56, "roll_rad": 0., "pitch_rad": 0.})


@pytest.mark.parametrize("drift_ns", [-25_000, 25_000])
def test_two_clock_rates_and_sudden_step(pro_bundle, drift_ns):
    stream = pro_bundle.nodes.camera_imu
    msg = sample()
    first = stream.sample(msg, STAMP, 0)
    # 100 ppm in either direction. Simulate 6,000 s without a wall-clock sleep.
    for i in range(1, 24_001):
        stamp = STAMP + i * 250_000_000
        now = i * (250_000_000 + drift_ns)
        packet = stream.sample(msg, stamp, now)
        assert packet and packet["epoch"] == first["epoch"]
        assert packet["stamp_ns"] == packet["accel_stamp_ns"] == stamp
    assert stream.sample(msg, stamp + 100_000_000, now + 5_000_000) is None
    assert stream.status()["reason"] == "capture_clock_discontinuity"
    assert stream.sample(msg, stamp + 10_000_000, now + 10_000_000)["epoch"] == first["epoch"]
    assert stream.status()["rejected_samples"] == 1


def test_optical_transform_and_frame_epoch(pro_bundle):
    from camera_imu import MANUAL_M

    # Check both origins independently against the S10 manual (millimetres).
    assert [x * 1000 for x in MANUAL_M] == pytest.approx([9.52, 34.09, 56.30])
    front = pro_bundle.device.CAMERA_MOUNTS["camera_front"]
    assert [x * 1000 for x in front] == pytest.approx([270.65, 0., 46.73])
    stream = pro_bundle.nodes.camera_imu
    first = stream.sample(sample(), STAMP, 0)
    second = stream.sample(sample(STAMP + 5_000_000, "body"), STAMP + 5_000_000, 5_000_000)
    assert first["epoch"] != second["epoch"]
    assert second["gyro_frame_id"] == second["accel_frame_id"] == "body"
    for sensor in ("gyro", "accel"):
        matrix = second["camera_from_" + sensor]
        t = second["camera_from_" + sensor + "_translation"]
        # Forward, left and up expressed in the optical frame.
        forward, left, up = zip(*matrix)
        assert forward == (0, 0, 1) and left == (-1, 0, 0) and up == (0, -1, 0)
        assert t == pytest.approx([-.03409, -.00957, -.26113])
    assert stream.status()["fusion"] == {"state": "unavailable", "reason": "separate_capture_clocks"}


def test_negative_stamp_uses_receipt_time_for_preview_only(pro_bundle, monkeypatch):
    monkeypatch.setattr(pro_bundle.device.time, "time", lambda: 1234.25)
    nodes = pro_bundle.nodes
    nodes.robot.subscriptions["/IMU"](sample(-1))
    assert last(nodes, "imu")["timestamp_ms"] == 1_234_250
    assert not nodes.publishers["imu_camera"].messages
    assert nodes.camera_imu.status()["reason"] == "invalid_measurement_stamp"


def test_rejection_logs_only_reason_changes_with_cooldown(pro_bundle, monkeypatch, capsys):
    now = 0.
    monkeypatch.setattr(pro_bundle.device.time, "monotonic", lambda: now)
    stream = pro_bundle.nodes.camera_imu
    for now in (0., 1., 11.):
        stream.sample(sample(frame="private_frame"), STAMP, int(now * 1e9))
    stream.sample(sample(), STAMP, int(now * 1e9))
    stream.sample(sample(frame="private_frame"), STAMP, int(now * 1e9))
    stream.sample(sample(), STAMP + 1, int(now * 1e9))
    stream.sample(sample(frame="private_frame"), STAMP, int(now * 1e9))
    logs = capsys.readouterr().out
    assert logs.count("camera IMU rejected: unsupported_input_frame") == 2
    assert "private_frame" not in logs
    assert stream.status()["rejected_samples"] == 5


def test_missing_algorithm_publisher_keeps_preview_and_odom(s10_ros, monkeypatch):
    from types import SimpleNamespace

    device, ros2 = s10_ros
    create = device.CoreBridge.create_publisher

    def create_publisher(self, lane, *args, **kwargs):
        if lane == "imu_camera":
            raise OSError()
        return create(self, lane, *args, **kwargs)

    monkeypatch.setattr(device.CoreBridge, "create_publisher", create_publisher)
    cameras = {k: "rtsp://example/" + k for k in device.CAMERA_LANES}
    nodes = device.S10Nodes({"camera_rtsp": cameras, "media_workers": True}, "test", ros2)
    try:
        sensor = device.S10StatePlugin(SimpleNamespace(start=lambda: None), nodes)
        expected = [{"topic": "/test/state/imu", "format": "data/json"}]
        cards = {t["name"]: t for t in sensor.get_tools()}
        assert cards["imu"]["topic_out"] == expected
        assert len(cards["odom"]["topic_out"]) == 2
        for action in ("start", "stop", "info"):
            result = sensor.dispatch(action, {"_tool_name": "imu"})
            assert result["topic_out"] == expected
        assert result["imu_status"]["reason"] == "imu_bridge_error"
        nodes.robot.subscriptions["/IMU"](sample())
        nodes.robot.subscriptions["/MOTION_INFO"](speed())
        assert last(nodes, "imu")["angular_velocity"]["z"] == -.03
        assert last(nodes, "odom_state")["imu"]["gyroscope"][2] == -.03
    finally:
        nodes.close()


def test_preview_and_camera_indices_survive_start_stop(pro_bundle):
    nodes, bundle = pro_bundle.nodes, pro_bundle.bundle
    callbacks = dict(nodes.robot.subscriptions)
    expected = [{"topic": "/test/state/imu", "format": "data/json"},
                {"name": "camera_imu", "topic": "/test/camera/rgbd/imu",
                 "format": "sensor/imu", "desc": "机身 IMU 六轴数据，供后续视觉惯性里程计开发使用"}]
    for action in ("info", "start", "stop", "info"):
        result = bundle.dispatch("imu", {"action": action})
        assert result["topic_out"] == expected
        assert ("imu_status" in result) == (action == "info")
    assert nodes.robot.subscriptions == callbacks
    assert not nodes.media_workers.started_calls
    callbacks["/IMU"](sample())
    assert last(nodes, "imu")["angular_velocity"]["z"] == -.03
    assert last(nodes, "imu_camera")["stamp_ns"] == STAMP


def test_preview_timeout_uses_last_input_and_stop_cancels_notice(pro_bundle, monkeypatch):
    nodes, bundle = pro_bundle.nodes, pro_bundle.bundle
    now = 0
    monkeypatch.setattr(pro_bundle.device.time, "monotonic", lambda: now / 1e9)
    monkeypatch.setattr(pro_bundle.device.time, "monotonic_ns", lambda: now)
    monkeypatch.setattr(pro_bundle.device.time, "time", lambda: 1234.25)
    receive = nodes.robot.subscriptions["/IMU"]
    messages = nodes.publishers["imu"].messages
    bundle.dispatch("imu", {"action": "start"})
    now = 500_000_000
    nodes._imu_unavailable()
    assert last(nodes, "imu") == {
        "available": False, "timestamp_ms": 1_234_250,
        "source": None, "reason": "waiting_for_upstream_imu",
    }
    assert not nodes.publishers["imu_camera"].messages
    receive(sample(STAMP + now))
    now += 5_000_000
    receive(sample(STAMP + now))
    now += 495_000_000
    nodes._imu_unavailable()
    assert len(messages) == 2 and last(nodes, "imu")["available"]
    now += 5_000_000
    nodes._imu_unavailable()
    assert last(nodes, "imu")["reason"] == "waiting_for_upstream_imu"
    now += 500_000_000
    nodes._imu_unavailable()
    assert len(messages) == 3
    receive(sample(STAMP + now))
    bundle.dispatch("imu", {"action": "stop"})
    now += 500_000_000
    nodes._imu_unavailable()
    assert len(messages) == 4 and last(nodes, "imu")["available"]
    assert len(nodes.publishers["imu_camera"].messages) == 3
