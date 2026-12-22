import json
import math

import pytest

from test_s10_monitor_runtime import pro_bundle, pro_entrypoint, pro_rpc, s10_ros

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
    assert len(tools["imu"]["topic_out"]) == 3
    assert nodes.publishers["imu_camera"].queue_settings == {"queue_depth": 40, "latest_only": False}
    assert not nodes.publishers["imu"].queue_settings
    assert "imu_status" not in tools["imu"]
    waiting = bundle.dispatch("imu", {"action": "info"})["imu_status"]
    assert waiting["reason"] == "waiting_for_body_imu"
    assert waiting["input_frame_id"] is None
    nodes.robot.subscriptions["/IMU"](sample())
    packet = last(nodes, "imu_camera")
    assert list(packet) == TIANYI_FIELDS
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
    assert result["imu_status"]["fusion"]["state"] == "unavailable"
    assert "imu_status" not in bundle.dispatch("odom", {"action": "info"})


def test_order_full_rate_and_preview_rate(pro_bundle, monkeypatch):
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
    assert len(nodes.publishers["imu"].messages) == 200
    assert 25 <= len(nodes.publishers["imu_state"].messages) <= 30
    assert nodes.camera_imu.status()["max_capture_gap_ns"] == 5_000_000
    now += 510_000_000
    assert nodes.camera_imu.status()["state"] == "unavailable"
    nodes._imu_unavailable()
    assert len(nodes.publishers["imu_camera"].messages) == 200
    nodes.robot.subscriptions["/IMU"](sample(3_000_000, "base_link"))
    assert len(nodes.publishers["imu_camera"].messages) == 200
    assert nodes.camera_imu.status()["reason"] == "duplicate_or_reordered_stamp"
    assert last(nodes, "imu")["nanosec"] == 3_000_000
    assert last(nodes, "imu_state")["timestamp_ms"] == 3
    now += 5_000_000
    next_stamp = packets[-1]["stamp_ns"] + 5_000_000
    nodes.robot.subscriptions["/IMU"](sample(next_stamp, "base_link"))
    p = last(nodes, "imu_camera")
    assert len(nodes.publishers["imu_camera"].messages) == 201
    assert p["stamp_ns"] == next_stamp
    assert p["epoch"] != packets[0]["epoch"]
    assert p["gyro_frame_id"] == "base_link"


@pytest.mark.parametrize("fault", ["no_stamp", "bad_ns", "zero", "negative", "nan", "inf",
                                  "accel_cov", "gyro_cov", "missing", "bad_frame"])
def test_invalid_measurement_preserves_old_ports(pro_bundle, fault):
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
    assert nodes.publishers["imu"].messages and nodes.publishers["imu_state"].messages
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
    raw, view = last(nodes, "imu"), last(nodes, "imu_state")
    for key, missing in groups.items():
        assert raw[key + "_covariance"] == msg[key + "_covariance"]
        assert raw[key + "_z"] == msg[key]["z"]
        if missing:
            assert key not in view
        else:
            assert view[key] == msg[key]
    assert view["available"] == (not all(groups.values()))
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
    assert last(nodes, "imu")["angular_velocity_z"] == -.03
    assert last(nodes, "imu_state")["available"]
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
    assert status["publication_attempts"] == 2 and status["rejected_samples"] == 4
    next_stamp = q["stamp_ns"] + 5_000_000
    r = stream.sample(sample(next_stamp), next_stamp, t + 615_000_000)
    assert r["stamp_ns"] == next_stamp
    assert r["epoch"] != p["epoch"]


def test_failure_isolation(pro_bundle, monkeypatch):
    nodes = pro_bundle.nodes
    def fail(*args):
        raise RuntimeError("injected bridge error")
    monkeypatch.setattr(nodes.publishers["imu_camera"], "publish", fail)
    nodes.robot.subscriptions["/IMU"](sample())
    nodes.robot.subscriptions["/MOTION_INFO"](speed())
    assert last(nodes, "imu")["linear_acceleration_z"] == 9.8
    assert last(nodes, "imu_state")["available"]
    assert last(nodes, "odom")["twist"][0] == -.2
    assert nodes.stream_status()["imu_camera"]["dropped"] == 1
    assert nodes.camera_imu.status()["reason"] == "imu_bridge_error"


def test_http_imu_port_order_and_info_diagnostics(pro_rpc):
    cards = pro_rpc("tools/list", {})["result"]["tools"]
    info = next(t for t in cards if t["name"] == "imu")
    assert [p["format"] for p in info["topic_out"]] == ["data/json", "data/json", "sensor/imu"]
    result = pro_rpc("tools/call", {"name": "imu", "arguments": {"action": "info"}})
    data = json.loads(result["result"]["content"][0]["text"])
    assert data["topic_out"] == info["topic_out"]
    assert "imu_status" not in info
    assert set(data) == {"topic_out", "state", "imu_status"}
    assert data["topic_out"][1]["topic"] == "/test/state/imu"
    assert info["topic_out"][2]["name"] == "camera_imu"
    assert info["topic_out"][2]["description"] == "相机 IMU（里程计输入）"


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
    assert status["publication_attempts"] == 43 and status["rejected_samples"] == 0
    assert status["epoch"] == json.loads(fifo.get_nowait()[2])["epoch"]
    stats = nodes.stream_status()[lane]
    assert (stats["received"], stats["published"], stats["dropped"]) == (43, 41, 2)
    assert len(nodes.publishers["imu"].messages) == 43
    assert last(nodes, "imu_state")["available"]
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


def test_negative_stamp_keeps_raw_and_preview_uses_receipt_time(pro_bundle, monkeypatch):
    nodes = pro_bundle.nodes
    monkeypatch.setattr(pro_bundle.device.time, "time", lambda: 1234.25)
    nodes.robot.subscriptions["/IMU"](sample(-1))
    assert last(nodes, "imu")["sec"] == -1
    assert last(nodes, "imu_state")["timestamp_ms"] == 1_234_250
    assert not nodes.publishers["imu_camera"].messages
    assert nodes.camera_imu.status()["reason"] == "invalid_measurement_stamp"


def test_preview_and_original_indices_survive_start_stop(pro_bundle):
    nodes, bundle = pro_bundle.nodes, pro_bundle.bundle
    callbacks = dict(nodes.robot.subscriptions)
    expected = [{"topic": "/test/imu", "format": "data/json"},
                {"topic": "/test/state/imu", "format": "data/json"},
                {"name": "camera_imu", "topic": "/test/camera/rgbd/imu",
                 "format": "sensor/imu", "description": "相机 IMU（里程计输入）"}]
    for action in ("info", "start", "stop", "info"):
        result = bundle.dispatch("imu", {"action": action})
        assert result["topic_out"] == expected
        assert ("imu_status" in result) == (action == "info")
    assert nodes.robot.subscriptions == callbacks
    assert not nodes.media_workers.started_calls
    nodes._imu_unavailable()
    assert not nodes.publishers["imu_state"].messages
    msg = sample()
    msg["angular_velocity_covariance"] = [-1.] + [0.] * 8
    callbacks["/IMU"](msg)
    assert last(nodes, "imu_state") == {
        "available": True, "timestamp_ms": STAMP // 1_000_000,
        "linear_acceleration": msg["linear_acceleration"],
    }
    assert last(nodes, "imu")["angular_velocity_z"] == -.03
    assert not nodes.publishers["imu_camera"].messages


def test_preview_timeout_once_per_outage_and_no_notices_while_stopped(pro_bundle, monkeypatch):
    nodes, bundle = pro_bundle.nodes, pro_bundle.bundle
    now = 0
    monkeypatch.setattr(pro_bundle.device.time, "monotonic", lambda: now / 1e9)
    monkeypatch.setattr(pro_bundle.device.time, "monotonic_ns", lambda: now)
    receive = nodes.robot.subscriptions["/IMU"]
    messages = nodes.publishers["imu_state"].messages
    nodes._imu_unavailable()
    assert not messages
    receive(sample())
    now = 5_000_000
    receive(sample(STAMP + now))  # Rate-limited, still counts as a fresh input.
    now = 500_000_000
    nodes._imu_unavailable()
    assert len(messages) == 1 and last(nodes, "imu_state")["available"]
    now += 5_000_000
    nodes._imu_unavailable()
    assert last(nodes, "imu_state")["reason"] == "waiting_for_upstream_imu"
    now += 500_000_000
    nodes._imu_unavailable()
    assert len(messages) == 2
    receive(sample(STAMP + now))
    bundle.dispatch("imu", {"action": "stop"})
    now += 500_000_000
    nodes._imu_unavailable()
    assert len(messages) == 3
    receive(sample(STAMP + now))
    now += 500_000_000
    nodes._imu_unavailable()
    bundle.dispatch("imu", {"action": "start"})
    nodes._imu_unavailable()
    assert len(messages) == 4 and last(nodes, "imu_state")["available"]
    receive(sample(STAMP + now))
    now += 500_000_000
    nodes._imu_unavailable()
    assert len(messages) == 6
    assert last(nodes, "imu_state")["reason"] == "waiting_for_upstream_imu"
    assert len(nodes.publishers["imu"].messages) == len(nodes.publishers["imu_camera"].messages) == 5


def test_no_valid_group_and_preview_failure_are_isolated(pro_bundle, monkeypatch):
    nodes = pro_bundle.nodes
    msg = sample()
    msg["linear_acceleration"]["y"] = math.nan
    msg["angular_velocity_covariance"] = [-1.]
    nodes.robot.subscriptions["/IMU"](msg)
    assert last(nodes, "imu_state") == {
        "available": False, "timestamp_ms": STAMP // 1_000_000,
        "source": None, "reason": "invalid_upstream_imu",
    }

    def fail(*args):
        raise RuntimeError("injected preview failure")

    nodes._imu_state_last = -math.inf
    monkeypatch.setattr(nodes.publishers["imu_state"], "publish", fail)
    nodes.robot.subscriptions["/IMU"](sample())
    assert nodes.stream_status()["imu_state"]["dropped"] == 1
    assert last(nodes, "imu_camera")["stamp_ns"] == STAMP
    assert last(nodes, "imu")["linear_acceleration_z"] == 9.8
