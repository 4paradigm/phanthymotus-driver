"""Front LiDAR depth card contracts and lifecycle without ROS or a robot."""
from __future__ import annotations

import importlib
import json
import os
import signal
import struct
import sys
import threading
import time
import zlib
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest
import yaml

from test_s10_pro_control import s10_ros

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "s10_pro"
IDENTITY = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
RECEIPT_STAMP = (1795180675, 778_123_456)


def module():
    return importlib.import_module("deep_robotics.s10_pro.front_depth")


class FakeWorker:
    def __init__(self, on_result, on_error):
        self.on_result, self.on_error = on_result, on_error
        self.jobs = []
        self.alive = False

    def start(self):
        self.alive = True

    def is_alive(self):
        return self.alive

    def submit(self, job):
        self.jobs.append(job)
        return True

    def complete(self, index=-1):
        from deep_robotics.s10_pro.depth_projection import project_depth, fill_depth_holes
        job = self.jobs[index]
        packet, stats = project_depth(job["cloud"], job["K"], job["transform"],
                                      min_depth_m=job["min_depth_m"],
                                      max_depth_m=job["max_depth_m"])
        packet, fill_stats = fill_depth_holes(packet)
        stats.update(fill_stats)
        self.on_result(job, packet, stats)

    def close(self):
        self.alive = False


@pytest.fixture
def rig(tmp_path, monkeypatch):
    depth = module()
    wall_ns = [RECEIPT_STAMP[0] * 10**9 + RECEIPT_STAMP[1]]
    monkeypatch.setattr(depth.time, "time_ns", lambda: wall_ns[0])
    from deep_robotics.s10_pro.undistortion import CameraUndistortion
    controller = CameraUndistortion(("camera_front",), config_path=tmp_path / "rgb.json",
                                   map_dir=tmp_path / "maps")
    publications, publishers = [], []
    timers, destroyed_timers, publisher_infos = [], [], []

    def sync_wall(msg, plugin_ref=None):
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        if (plugin_ref is not None and plugin_ref._last_stamp is not None
                and stamp is not None and type(getattr(stamp, "sec", None)) is int
                and type(getattr(stamp, "nanosec", None)) is int
                and stamp.sec >= 0 and 0 <= stamp.nanosec < 1_000_000_000):
            s_ns = stamp.sec * 10**9 + stamp.nanosec
            if s_ns > plugin_ref._last_stamp:
                wall_ns[0] += s_ns - plugin_ref._last_stamp

    class CompressedImage:
        def __init__(self):
            self.header = SimpleNamespace(frame_id="", stamp=SimpleNamespace(sec=0, nanosec=0))
            self.format, self.data = "", b""

    class String:
        def __init__(self):
            self.data = ""

    sensor = ModuleType("sensor_msgs.msg")
    sensor.CompressedImage = CompressedImage
    std_msgs = ModuleType("std_msgs.msg")
    std_msgs.String = String
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", sensor)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs)
    monkeypatch.setattr(depth, "DepthWorker", FakeWorker)

    plugin_box = []
    relays = []
    class FakeRelay:
        def __init__(self, config, topic, rate_hz, on_message, on_error):
            self.topic, self._raw_on_message, self.on_error = topic, on_message, on_error
            self.alive = False
            relays.append(self)
        def on_message(self, msg):
            sync_wall(msg, plugin_box[0] if plugin_box else None)
            return self._raw_on_message(msg)
        def start(self):
            self.alive = True
        def is_alive(self):
            return self.alive
        def close(self):
            self.alive = False
        def status(self):
            return {'state': 'streaming' if self.alive else 'stopped'}
    monkeypatch.setattr(depth, "CloudRelay", FakeRelay)

    mount_publications = []
    publisher = SimpleNamespace(publish=publications.append)
    mount_publisher = SimpleNamespace(publish=mount_publications.append)
    def create_publisher(lane, topic, message_type):
        publishers.append((lane, topic, message_type))
        return mount_publisher if message_type is String else publisher
    def create_timer(period, callback, **kwargs):
        timer = SimpleNamespace(period=period, callback=callback)
        timers.append(timer)
        return timer

    nodes = SimpleNamespace(
        robot=SimpleNamespace(create_timer=create_timer, destroy_timer=destroyed_timers.append,
                              get_publishers_info_by_topic=lambda topic: list(publisher_infos)),
        bridge=SimpleNamespace(create_publisher=create_publisher),
        robot_executor_status=lambda: {"state": "running", "error": None, "thread_alive": True},
        camera_undistortion=controller, front_depth_input=None,
        front_camera_frame=lambda: (controller.generation('camera_front'), time.monotonic(), b'front-jpeg'),
        body_pose_sample=lambda source_stamp_ns=None, max_age_s=1.0: {
            "height_m": 0.395, "roll_rad": 0.0, "pitch_rad": 0.0})
    extrinsics_path = tmp_path / "extrinsics.json"
    monkeypatch.setenv("S10_FRONT_CAMERA_EXTRINSICS", str(extrinsics_path))
    plugin = depth.FrontDepthPlugin({}, "robot", nodes, config_path=tmp_path / "depth.json")
    plugin_box.append(plugin)
    def receive(msg):
        sync_wall(msg, plugin)
        return nodes.front_depth_input[1](msg)
    return SimpleNamespace(plugin=plugin, nodes=nodes, controller=controller, relays=relays,
                           publications=publications, mount_publications=mount_publications,
                           receive=receive, wall_ns=wall_ns,
                           path=tmp_path / "depth.json",
                           extrinsics_path=extrinsics_path, timers=timers,
                           destroyed_timers=destroyed_timers, publisher_infos=publisher_infos,
                           publishers=publishers)


def deployment_calibration(rig, **changes):
    # Synthetic transform: cloud +X is optical +Z; never a hardware default.
    record = {
        "version": 1, "camera_id": "deeprobotics/s10_pro/camera_front",
        "front_camera_stream": "rtsp://10.21.33.103:8554/video4",
        "cloud_topic": "/LIDAR/POINTS", "cloud_frame_id": "lidar_link",
        "camera_optical_frame_id": "measured_front_optical",
        "translation_unit": "m", "camera_axes": "x_right_y_down_z_forward",
        "camera_optical_from_cloud":
            [[0, 0, -1, 1], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1]],
        **changes,
    }
    rig.extrinsics_path.write_text(json.dumps(record))
    return record


def test_canvas_has_no_topic_frame_or_matrix_settings(rig):
    properties = rig.plugin.get_tool()["configSchema"]["properties"]
    assert set(properties) == {"min_depth_m", "max_depth_m", "rate_hz", "allow_standard_extrinsics"}


def test_unavailable_packaged_intrinsics_surfaces_the_resource_reason(rig, monkeypatch):
    configure(rig)
    reason = 'cannot load camera intrinsics /driver/resource/calibration/s10_pro_camera_intrinsics.json'
    monkeypatch.setattr(rig.controller, 'calibration', lambda lane: (None, reason))
    result = rig.plugin.dispatch('start', {})
    assert result['code'] == 'CALIBRATION_INVALID'
    assert reason in result['message']
    assert rig.nodes.front_depth_input is None


@pytest.mark.parametrize('frame', [None, (0, 0, b'old-image'), (999, None, b'wrong-generation')])
def test_standalone_card_rejects_missing_stale_or_wrong_generation_rgb(rig, frame):
    configure(rig)
    rig.plugin.dispatch('start', {})
    rig.nodes.front_camera_frame = lambda: frame
    rig.receive(cloud())
    assert not rig.plugin._worker.jobs
    assert rig.plugin.dispatch('info', {})['error_code'] == 'FRONT_RGB_UNAVAILABLE'


def test_standalone_card_supplies_front_rgb_without_another_card(rig):
    configure(rig)
    rig.plugin.dispatch('start', {})
    rig.receive(cloud())
    assert rig.plugin._worker.jobs[0]['jpeg'] == b'front-jpeg'
    assert rig.plugin._worker.jobs[0]['rgb_received_monotonic'] > 0
    assert not rig.plugin.get_tool().get('topic_in')


def test_missing_calibration_is_explicit_and_persists_in_status(rig):
    result = rig.plugin.dispatch("start", {})
    assert result["state"] == "error"
    assert result["code"] == "CALIBRATION_MISSING"
    assert str(rig.extrinsics_path) in result["message"]
    info = rig.plugin.dispatch("info", {})
    assert info["state"] == "error" and info["error_code"] == "CALIBRATION_MISSING"
    assert info["config"]["camera_optical_from_cloud"] is None
    assert rig.nodes.front_depth_input is None and not rig.path.exists()


def test_default_canvas_start_loads_directed_calibration_readonly(rig):
    record = deployment_calibration(rig)
    before = rig.extrinsics_path.read_bytes()
    result = rig.plugin.dispatch("start", {})
    assert result["state"] == "running", result
    assert rig.nodes.front_depth_input[0] == "/LIDAR/POINTS"
    message = cloud(frame="lidar_link")
    message.data = struct.pack("<fff", 2, 1, 1)
    rig.receive(message)
    rig.plugin._worker.complete()
    output = rig.publications[-1]
    assert output.header.frame_id == "measured_front_optical"
    assert (output.header.stamp.sec, output.header.stamp.nanosec) == RECEIPT_STAMP
    raw = zlib.decompress(output.data)
    assert struct.unpack_from("<H", raw, (453 * 640 + 337) * 2)[0] == 2000
    assert result["config"]["cloud_frame_id"] == "lidar_link"
    metadata = rig.plugin.dispatch("info", {})["camera_info"][0]["vendor"]
    assert metadata["camera_optical_from_cloud"] == record["camera_optical_from_cloud"]
    assert metadata["extrinsics_source"] == "file:" + str(rig.extrinsics_path)
    assert metadata["reprojection_verified"] is False
    assert rig.extrinsics_path.read_bytes() == before
    assert not rig.path.exists()


def test_confirmed_robot_mounting_record_projects_front_right_and_up(rig):
    path = DRIVER / "resource/calibration/s10_pro_standard_front.json"
    plugin = module().FrontDepthPlugin({"camera_front_depth": {"allow_standard_extrinsics": False}}, "robot", rig.nodes,
                                      config_path=rig.path, extrinsics_path=path)
    assert plugin.dispatch("start", {})["code"] == "STANDARD_EXTRINSICS_DISABLED"
    assert plugin.dispatch("config", {"allow_standard_extrinsics": True})["state"] == "configured"
    result = plugin.dispatch("start", {})
    assert result["state"] == "running" and result["calibration_warning"]
    # Body points: two metres in front of the optical centre, then right/up.
    points = [(2.27065, 0, .04673), (2.27065, -1, .04673), (2.27065, 0, 1.04673)]
    message = cloud(frame="lidar_link")
    message.width = 3
    message.row_step = 36
    message.data = b''.join(struct.pack('<fff', *point) for point in points)
    rig.receive(message)
    plugin._worker.complete()
    depths = struct.unpack('<307200H', zlib.decompress(rig.publications[-1].data))
    assert depths[243 * 640 + 337] == 2000
    assert depths[243 * 640 + 494] == 2000
    assert depths[33 * 640 + 337] == 2000
    assert sum(value != 0 for value in depths) == 3
    assert result['camera_info'][0]['vendor']['reprojection_verified'] is False
    plugin.stop()


def test_confirmed_robot_transform_maps_its_optical_centre_to_zero():
    from deep_robotics.s10_pro.depth_projection import validate_transform
    record = json.loads((DRIVER / 'resource/calibration/s10_pro_standard_front.json').read_text())
    matrix = validate_transform(record['camera_optical_from_cloud'])
    camera_origin = [.27065, 0, .04673, 1]
    transformed = [sum(row[i] * camera_origin[i] for i in range(4)) for row in matrix]
    assert transformed == pytest.approx([0, 0, 0, 1])


def automatic_plugin(rig, monkeypatch, identity):
    monkeypatch.delenv('S10_FRONT_CAMERA_EXTRINSICS')
    monkeypatch.setattr(module(), 'read_robot_identity', lambda config: identity, raising=False)
    plugin = module().FrontDepthPlugin({}, 'robot', rig.nodes, config_path=rig.path)
    # Reproduce a fresh deployment with an empty data volume.
    plugin.extrinsics_path = rig.extrinsics_path
    return plugin


def test_empty_data_volume_uses_standard_calibration_by_default(rig, monkeypatch):
    plugin = automatic_plugin(rig, monkeypatch,
        '482fc8b97c9e88f56cad0e892fc3ebfecddc47c570d078588e448d81945b6640')
    assert plugin.get_tool()['configSchema']['properties']['allow_standard_extrinsics']['default'] is True
    defaults = yaml.safe_load((DRIVER / 'config.yaml').read_text())
    assert defaults['camera_front_depth']['allow_standard_extrinsics'] is True
    assert plugin.dispatch('config', {'allow_standard_extrinsics': 'false'})['state'] == 'error'
    result = plugin.dispatch('start', {})
    try:
        assert result['state'] == 'running', result
        assert result['config']['cloud_frame_id'] == 'lidar_link'
        assert result['config']['camera_optical_from_cloud'] == [
            [0, -1, 0, 0], [0, 0, -1, .04673],
            [1, 0, 0, -.27065], [0, 0, 0, 1]]
        assert result['camera_info'][0]['vendor']['extrinsics_source'].startswith('bundled:')
        assert not rig.extrinsics_path.exists()
        assert not rig.path.exists()
        assert result['calibration_warning']
        assert result['camera_info'][0]['vendor']['reprojection_verified'] is False
        assert plugin.dispatch('config', {'allow_standard_extrinsics': False})['state'] == 'configured'
        assert plugin.dispatch('start', {})['code'] == 'CALIBRATION_MISSING'
    finally:
        plugin.stop()


def test_another_standard_robot_reuses_model_calibration(rig, monkeypatch):
    plugin = automatic_plugin(rig, monkeypatch, '0' * 64)
    assert plugin.dispatch('config', {'allow_standard_extrinsics': True})['state'] == 'configured'
    try:
        result = plugin.dispatch('start', {})
        assert result['state'] == 'running', result
        assert result['config']['cloud_frame_id'] == 'lidar_link'
        vendor = result['camera_info'][0]['vendor']
        assert vendor['reprojection_verified'] is False
        assert vendor['temporal_synchronization'] is False
    finally:
        plugin.stop()


def test_standard_profile_does_not_require_identity_ssh(rig, monkeypatch):
    plugin = automatic_plugin(rig, monkeypatch, None)
    assert plugin.dispatch('config', {'allow_standard_extrinsics': True})['state'] == 'configured'
    def unavailable(config):
        raise RuntimeError('identity unavailable')
    monkeypatch.setattr(module(), 'read_robot_identity', unavailable, raising=False)
    try:
        result = plugin.dispatch('start', {})
        assert result['state'] == 'running', result
    finally:
        plugin.stop()


@pytest.mark.parametrize('contents, code', [
    (None, 'CALIBRATION_MISSING'), ('{broken', 'CALIBRATION_INVALID'),
    ('{}', 'CALIBRATION_INVALID')])
def test_missing_or_invalid_standard_profile_is_explicit(rig, monkeypatch, tmp_path, contents, code):
    directory = tmp_path / 'bundled'
    directory.mkdir()
    if contents is not None:
        (directory / 's10_pro_standard_front.json').write_text(contents)
    monkeypatch.setattr(module(), 'BUNDLED_CALIBRATIONS', directory)
    plugin = automatic_plugin(rig, monkeypatch, '0' * 64)
    assert plugin.dispatch('config', {'allow_standard_extrinsics': True})['state'] == 'configured'
    result = plugin.dispatch('start', {})
    assert result['code'] == code, result
    assert 's10_pro_standard_front.json' in result['message']
    assert rig.nodes.front_depth_input is None


def test_deployment_override_takes_precedence_over_standard_profile(rig, monkeypatch):
    plugin = automatic_plugin(rig, monkeypatch, '0' * 64)
    assert plugin.dispatch('config', {'allow_standard_extrinsics': True})['state'] == 'configured'
    record = deployment_calibration(rig)
    try:
        result = plugin.dispatch('start', {})
        assert result['state'] == 'running', result
        assert result['config']['camera_optical_from_cloud'] == record['camera_optical_from_cloud']
        assert result['camera_info'][0]['vendor']['extrinsics_source'] == 'file:' + str(rig.extrinsics_path)
    finally:
        plugin.stop()


def test_explicit_missing_calibration_path_does_not_use_bundled_record(rig, monkeypatch):
    def unexpected(config):
        pytest.fail('an explicit missing calibration must not perform identity discovery')
    monkeypatch.setattr(module(), 'read_robot_identity', unexpected, raising=False)
    assert rig.plugin.dispatch('config', {'allow_standard_extrinsics': True})['state'] == 'configured'
    assert rig.plugin.dispatch('start', {})['code'] == 'CALIBRATION_MISSING'


def test_present_invalid_deployment_record_does_not_use_bundled_record(rig, monkeypatch):
    plugin = automatic_plugin(rig, monkeypatch,
        '482fc8b97c9e88f56cad0e892fc3ebfecddc47c570d078588e448d81945b6640')
    assert plugin.dispatch('config', {'allow_standard_extrinsics': True})['state'] == 'configured'
    rig.extrinsics_path.write_text('{}')
    assert plugin.dispatch('start', {})['code'] == 'CALIBRATION_INVALID'
    assert rig.nodes.front_depth_input is None


def test_standard_profile_is_reloaded_after_stop(rig, monkeypatch, tmp_path):
    import shutil
    directory = tmp_path / 'bundled'
    directory.mkdir()
    path = directory / 's10_pro_standard_front.json'
    shutil.copy(DRIVER / 'resource/calibration/s10_pro_standard_front.json', path)
    monkeypatch.setattr(module(), 'BUNDLED_CALIBRATIONS', directory)
    plugin = automatic_plugin(rig, monkeypatch, '0' * 64)
    assert plugin.dispatch('config', {'allow_standard_extrinsics': True})['state'] == 'configured'
    assert plugin.dispatch('start', {})['state'] == 'running'
    plugin.stop()
    path.write_text('{}')
    assert plugin.dispatch('start', {})['code'] == 'CALIBRATION_INVALID'


def test_image_copied_calibration_can_start_with_an_empty_volume(rig, monkeypatch, tmp_path):
    import shlex
    import shutil
    image_root = tmp_path / 'image'
    # Stage the actual Docker COPY sources for calibration, not a test fixture.
    for line in (DRIVER / 'Dockerfile').read_text().splitlines():
        if not line.startswith('COPY ') or '--from=' in line:
            continue
        *sources, destination = shlex.split(line)[1:]
        if '/resource/calibration' not in destination:
            continue
        target = image_root / destination.lstrip('/')
        for source in sources:
            shutil.copytree(DRIVER / source, target, dirs_exist_ok=True)
    monkeypatch.setattr(module(), 'BUNDLED_CALIBRATIONS',
                        image_root / 'work/deep_robotics/s10_pro/resource/calibration')
    from deep_robotics.s10_pro import undistortion
    calibrations = undistortion._load_calibrations(
        image_root / 'work/deep_robotics/s10_pro/resource/calibration/s10_pro_camera_intrinsics.json')
    assert calibrations['deeprobotics/s10_pro/camera_front']['K'][0] == 314.963248
    plugin = automatic_plugin(rig, monkeypatch,
        '482fc8b97c9e88f56cad0e892fc3ebfecddc47c570d078588e448d81945b6640')
    assert plugin.dispatch('config', {'allow_standard_extrinsics': True})['state'] == 'configured'
    try:
        result = plugin.dispatch('start', {})
        assert result['state'] == 'running', result
        assert not rig.extrinsics_path.exists()
    finally:
        plugin.stop()


@pytest.mark.parametrize("changes", [
    {"version": 2}, {"version": True}, {"translation_unit": "mm"},
    {"camera_axes": "x_forward_y_left_z_up"},
    {"camera_id": "deeprobotics/s10_pro/camera_rear"},
    {"front_camera_stream": "rtsp://10.21.33.103:8554/video0"},
    {"camera_optical_frame_id": ""}, {"cloud_frame_id": ""},
    {"cloud_frame_id": "map"}, {"cloud_topic": "/ALIGNED_POINTS"},
    {"camera_optical_from_cloud": None},
    {"camera_optical_from_cloud": [[-1, 0, 0, 0], [0, 1, 0, 0],
                                   [0, 0, 1, 0], [0, 0, 0, 1]]},
])
def test_invalid_deployment_record_never_falls_back_to_maintenance_config(rig, changes):
    configure(rig)
    deployment_calibration(rig, **changes)
    result = rig.plugin.dispatch("start", {})
    assert result["state"] == "error", result
    assert result["code"] == "CALIBRATION_INVALID"
    assert rig.nodes.front_depth_input is None and not rig.publications


def test_corrupt_or_incomplete_record_is_not_used(rig):
    for contents in ["{broken", "[]", '{"version": 1}']:
        rig.extrinsics_path.write_text(contents)
        result = rig.plugin.dispatch("start", {})
        assert result["state"] == "error" and result["code"] == "CALIBRATION_INVALID"
    assert rig.nodes.front_depth_input is None


def test_present_deployment_record_owns_topic_and_frame(rig):
    configure(rig)
    deployment_calibration(rig)
    result = rig.plugin.dispatch("start", {})
    assert result["config"]["cloud_topic"] == "/LIDAR/POINTS"
    assert result["config"]["cloud_frame_id"] == "lidar_link"
    rig.receive(cloud(frame="front_lidar"))
    assert not rig.plugin._worker.jobs and not rig.publications


def test_record_is_bound_to_configured_front_stream(rig):
    deployment_calibration(rig)
    plugin = module().FrontDepthPlugin(
        {"camera_rtsp": {"camera_front": "rtsp://another-robot:8554/video4"}},
        "robot", rig.nodes, config_path=rig.path, extrinsics_path=rig.extrinsics_path)
    result = plugin.dispatch("start", {})
    assert result["state"] == "error" and result["code"] == "CALIBRATION_INVALID"
    assert rig.nodes.front_depth_input is None


def test_restart_reloads_record_and_never_reuses_removed_automatic_matrix(rig):
    deployment_calibration(rig)
    assert rig.plugin.dispatch("start", {})["state"] == "running"
    binding = rig.nodes.front_depth_input
    assert rig.plugin.dispatch("start", {})["state"] == "running"
    assert rig.nodes.front_depth_input is binding
    assert rig.nodes.front_depth_input is not None
    rig.plugin.dispatch("stop", {})
    deployment_calibration(rig, camera_optical_frame_id="new_optical_frame")
    assert rig.plugin.dispatch("start", {})["camera_info"][0]["vendor"]["frame_id"] == "new_optical_frame"
    rig.plugin.dispatch("stop", {})
    rig.extrinsics_path.unlink()
    result = rig.plugin.dispatch("start", {})
    assert result["state"] == "error" and result["code"] == "CALIBRATION_MISSING"
    assert not rig.publications


@pytest.mark.parametrize("publishers,code,state", [
    (0, "CLOUD_PUBLISHER_UNAVAILABLE", "no_publisher"),
    (1, "CLOUD_DATA_TIMEOUT", "stale"),
])
def test_source_timeout_distinguishes_absent_and_silent_publishers(rig, monkeypatch,
                                                                 publishers, code, state):
    configure(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, "monotonic", lambda: clock[0])
    rig.publisher_infos.extend([SimpleNamespace()] * publishers)
    result = rig.plugin.dispatch("start", {})
    assert result["input"]["state"] == "waiting"
    assert result["input"]["observed_frame_id"] is None
    assert len(rig.timers) == 1
    clock[0] = 104.
    rig.timers[0].callback()
    info = rig.plugin.dispatch("info", {})
    assert info["state"] == "error" and info["error_code"] == code
    assert "/raw/front" in info["last_error"]
    assert info["input"]["state"] == state
    assert info["input"]["publisher_count"] == publishers
    assert not rig.plugin._worker.jobs and not rig.publications


def test_valid_cloud_recovers_timeout_and_reports_actual_frame(rig, monkeypatch):
    configure(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, "monotonic", lambda: clock[0])
    rig.plugin.dispatch("start", {})
    clock[0] = 104.
    rig.timers[0].callback()
    assert rig.plugin.dispatch("info", {})["state"] == "error"
    rig.receive(cloud())
    rig.plugin._worker.complete()
    info = rig.plugin.dispatch("info", {})
    assert info["state"] == "running" and info["error_code"] is None
    assert info["input"]["state"] == "live"
    assert info["input"]["observed_frame_id"] == "front_lidar"
    assert info["input"]["last_valid_cloud_age_s"] == 0
    clock[0] = 108.
    rig.timers[0].callback()
    assert rig.plugin.dispatch("info", {})["input"]["state"] == "stale"


def test_missing_cloud_recovers_and_publishes_through_ssh(rig, monkeypatch):
    deployment_calibration(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, "monotonic", lambda: clock[0])
    rig.plugin.dispatch("start", {})
    clock[0] += 3.1
    rig.timers[0].callback()
    rig.timers[0].callback()
    assert len(rig.relays) == 1
    relay, = rig.relays
    assert relay.topic == "/LIDAR/POINTS"
    relay.on_error("CLOUD_RELAY_FAILED", "SSH disconnected")
    assert rig.plugin.dispatch("info", {})["error_code"] == "CLOUD_RELAY_FAILED"
    message = cloud(frame="lidar_link")
    message.data = struct.pack("<fff", 2, 0, 1)  # 2 m on the calibrated optical axis.
    relay.on_message(message)
    rig.receive(cloud(sec=11, frame="lidar_link"))
    worker = rig.plugin._worker
    assert len(worker.jobs) == 1
    worker.complete()
    info = rig.plugin.dispatch("info", {})
    assert info["input"]["transport"] == "ssh" and info["input"]["state"] == "live"
    assert info["state"] == "running" and info["stats"]["published"] == 1
    raw = zlib.decompress(bytes(rig.publications[0].data))
    assert len(raw) == 640 * 480 * 2 and 2000 in memoryview(raw).cast("H")
    relay.on_error("CLOUD_RELAY_STALE", "stale SSH response")
    rig.timers[0].callback()
    worker.complete()
    info = rig.plugin.dispatch("info", {})
    assert info["input"]["state"] == "stale" and info["stats"]["published"] == 1
    clock[0] += 0.25
    relay.on_message(cloud(sec=12, frame="lidar_link"))
    assert rig.plugin.dispatch("info", {})["error_code"] is None
    clock[0] += 4
    rig.timers[0].callback()
    assert rig.plugin.dispatch("info", {})["error_code"] == "CLOUD_RELAY_DATA_TIMEOUT"
    rig.plugin.dispatch("stop", {})
    assert not relay.is_alive()
    rig.plugin.dispatch("start", {})
    relay.on_message(cloud(sec=12, frame="lidar_link"))
    relay.on_error("CLOUD_RELAY_FAILED", "old session")
    assert not rig.plugin._worker.jobs
    assert rig.plugin.dispatch("info", {})["input"]["transport"] == "ros"
    assert rig.plugin.dispatch("info", {})["error_code"] is None


def test_direct_recovery_releases_pending_ssh_reader(rig, monkeypatch):
    configure(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, "monotonic", lambda: clock[0])
    rig.plugin.dispatch("start", {})
    tick = rig.timers[0].callback
    clock[0] += 4
    rig.receive(cloud(sec=10))
    tick()
    assert not rig.relays
    clock[0] += 4
    tick()
    assert len(rig.relays) == 1
    relay, = rig.relays
    rig.receive(cloud(sec=11))
    relay.on_message(cloud(sec=12))
    relay.on_error("CLOUD_RELAY_FAILED", "raced with direct recovery")
    tick()
    assert not relay.is_alive()
    assert rig.plugin.dispatch("info", {})["input"]["transport"] == "ros"
    assert rig.plugin.dispatch("info", {})["error_code"] is None
    assert len(rig.plugin._worker.jobs) == 2
    clock[0] += 4
    tick()
    assert len(rig.relays) == 2
    relay.on_message(cloud(sec=13))
    assert len(rig.plugin._worker.jobs) == 2
    rig.plugin.dispatch("config", {"rate_hz": 4})
    assert not rig.relays[-1].is_alive()


def test_mismatched_frame_is_diagnostic_and_never_replaces_calibrated_frame(rig):
    deployment_calibration(rig)
    rig.plugin.dispatch("start", {})
    rig.receive(cloud(frame="map"))
    info = rig.plugin.dispatch("info", {})
    assert info["error_code"] == "CLOUD_FRAME_MISMATCH"
    assert info["input"]["observed_frame_id"] == "map"
    assert info["config"]["cloud_frame_id"] == "lidar_link"
    assert not rig.plugin._worker.jobs and not rig.publications


def test_watchdog_is_owned_by_session_and_late_callbacks_are_ignored(rig, monkeypatch):
    configure(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, "monotonic", lambda: clock[0])
    rig.plugin.dispatch("start", {})
    rig.plugin.dispatch("start", {})
    assert len(rig.timers) == 1
    old = rig.timers[0]
    rig.plugin.dispatch("stop", {})
    assert rig.destroyed_timers == [old]
    rig.plugin.dispatch("start", {})
    clock[0] = 104.
    old.callback()
    assert rig.plugin.dispatch("info", {})["state"] == "running"
    assert rig.plugin.dispatch("info", {})["input"]["state"] == "waiting"
    rig.plugin.dispatch("config", {"rate_hz": 4})
    assert rig.destroyed_timers == rig.timers
    assert rig.plugin.dispatch("info", {})["input"]["state"] == "idle"


def test_failed_watchdog_creation_detaches_depth_input_and_closes_worker(rig):
    configure(rig)
    def fail_timer(*args, **kwargs):
        raise RuntimeError("timer unavailable")
    rig.nodes.robot.create_timer = fail_timer
    result = rig.plugin.dispatch("start", {})
    assert result["state"] == "error" and "timer unavailable" in result["message"]
    assert rig.nodes.front_depth_input is None
    assert rig.plugin._worker is None


def test_repeated_malformed_payloads_never_refresh_valid_input_health(rig, monkeypatch):
    configure(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, "monotonic", lambda: clock[0])
    rig.publisher_infos.append(SimpleNamespace())
    rig.plugin.dispatch("start", {})
    for index in range(1, 5):
        clock[0] = 100. + index
        message = cloud(sec=10 + index)
        message.data = b'\0' * 3
        rig.receive(message)
    rig.timers[0].callback()
    info = rig.plugin.dispatch("info", {})
    assert info["input"]["last_valid_cloud_age_s"] is None
    assert info["input"]["state"] == "stale"
    assert info["error_code"] == "INVALID_CLOUD"
    assert "truncated" in info["last_error"]
    assert not rig.plugin._worker.jobs and not rig.publications


def test_valid_throttled_clouds_keep_input_live_at_low_output_rate(rig, monkeypatch):
    configure(rig, rate_hz=.1)
    clock = [100.]
    monkeypatch.setattr(module().time, "monotonic", lambda: clock[0])
    rig.publisher_infos.append(SimpleNamespace())
    rig.plugin.dispatch("start", {})
    rig.receive(cloud())
    rig.plugin._worker.complete()
    clock[0] = 104.
    rig.receive(cloud(sec=14))
    rig.timers[0].callback()
    info = rig.plugin.dispatch("info", {})
    assert info["input"]["state"] == "live" and info["error_code"] is None
    assert info["input"]["last_valid_cloud_age_s"] == 0
    assert len(rig.plugin._worker.jobs) == 1  # Receipt health is independent of output throttling.


def test_throttled_cloud_advances_source_order(rig, monkeypatch):
    configure(rig, rate_hz=1)
    clock = [100.]
    monkeypatch.setattr(module().time, "monotonic", lambda: clock[0])
    rig.plugin.dispatch("start", {})
    receive = rig.receive
    receive(cloud(sec=10))
    clock[0] += 0.5
    receive(cloud(sec=12))
    clock[0] += 0.5
    receive(cloud(sec=11))
    assert rig.plugin.dispatch("info", {})["error_code"] == "INVALID_CLOUD"
    receive(cloud(sec=13))
    assert [job["source_stamp"][0] for job in rig.plugin._worker.jobs] == [10, 13]


def test_stream_binding_errors_do_not_expose_rtsp_credentials(rig):
    deployment_calibration(rig)
    plugin = module().FrontDepthPlugin(
        {"camera_rtsp": {"camera_front": "rtsp://viewer:not-a-real-secret@camera:8554/video4"}},
        "robot", rig.nodes, config_path=rig.path, extrinsics_path=rig.extrinsics_path)
    result = plugin.dispatch("start", {})
    assert result["state"] == "error" and result["code"] == "CALIBRATION_INVALID"
    assert "not-a-real-secret" not in result["message"]


def test_continuing_frame_errors_keep_calibration_diagnostic(rig, monkeypatch):
    configure(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, 'monotonic', lambda: clock[0])
    rig.plugin.dispatch('start', {})
    for instant in (100., 102., 104.):
        clock[0] = instant
        rig.receive(cloud(frame='map'))
        rig.timers[0].callback()
    assert rig.plugin.dispatch('info', {})['error_code'] == 'CLOUD_FRAME_MISMATCH'
    assert not rig.relays


def configure(rig, **values):
    result = rig.plugin.dispatch("config", {
        "cloud_topic": "/raw/front", "cloud_frame_id": "front_lidar",
        "camera_optical_from_cloud": IDENTITY, **values})
    assert result["state"] == "configured", result
    return result


def cloud(sec=10, nanosec=123, frame="front_lidar"):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
        width=1, height=1, is_bigendian=False, point_step=12, row_step=12,
        fields=[SimpleNamespace(name=name, offset=i * 4, datatype=7, count=1)
                for i, name in enumerate(("x", "y", "z"))],
        data=struct.pack("<fff", 0, 0, 2))


def test_catalogue_and_runtime_advertise_exactly_one_new_card(monkeypatch, tmp_path):
    depth = module()
    monkeypatch.syspath_prepend(str(DRIVER))
    monkeypatch.setenv("S10_FRONT_DEPTH_CONFIG", str(tmp_path / "depth.json"))
    monkeypatch.setenv("S10_CAMERA_UNDISTORT_CONFIG", str(tmp_path / "rgb.json"))
    device = importlib.import_module("device")
    # No interface enumeration, network service, or native controller is needed
    # to inspect card definitions. Spatial construction has unrelated host I/O.
    monkeypatch.setattr(device, "S10ControlledSpatialPlugin", lambda *a: SimpleNamespace(
        get_tool=lambda: {"name": "controlled_spatial"}))
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    plugins = device.build_plugins(config)
    cards = [card for p in plugins for card in
             (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])]
    assert sum(c["name"] == "camera_front_depth" for c in cards) == 1
    manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text())
    assert sum(c["name"] == "camera_front_depth" for c in manifest["cards"]) == 1
    assert any(isinstance(p, depth.FrontDepthPlugin) for p in plugins)


def test_card_wire_contract_geometry_and_time_provenance(rig):
    card = rig.plugin.get_tool()
    assert card["name"] == "camera_front_depth" and card["type"] == "sensor"
    assert [entry["topic"] for entry in card["topic_out"]] == [
        "/robot/camera_front/depth"]
    assert all(entry["format"] == "image/depth-zlib" for entry in card["topic_out"])
    assert not card.get("topic_in")
    assert set(card["inputSchema"]["x-action-params"]) == {"start", "stop", "info", "config"}
    info = card["camera_info"][0]
    assert len(card["camera_info"]) == 1
    assert (info["width"], info["height"]) == (640, 480)
    cal, _ = rig.controller.calibration("camera_front")
    assert info["K"][4] == pytest.approx(cal["K"][4] * 4 / 3)
    assert info["K"][5] == pytest.approx((cal["K"][5] + .5) * 4 / 3 - .5)
    assert info["D"] == [0.] * 5 and info["distortion_model"] == "pinhole"
    vendor = info["vendor"]
    assert vendor["depth_scale_m"] == .001 and vendor["invalid_depth_value"] == 0
    assert vendor["depth_quantity"] == "optical_z" and vendor["sparse"] is False
    assert vendor["hole_filling"] is True
    assert vendor["depth_source"] == "lidar_monocular_fusion"
    assert vendor["interpolated_pixels_are_measured"] is False
    assert not vendor.get("raw_depth_topic")
    assert vendor["depth_aligned_to_rgb"] is False
    assert vendor["timestamp_source"] == "lidar_source_mapped"
    assert vendor["timestamp_semantics"] == "source_capture_mapped"
    assert vendor["source_stamp_preserved"] is True
    assert vendor["hardware_capture_timestamp_available"] is True
    assert vendor["clock_reference"]["clock_id"] == "host_realtime"
    assert vendor["clock_reference"]["timestamp_basis"] == "host_realtime"
    assert vendor["clock_reference"]["domain_id"]
    mount = vendor["body_mount"]
    assert mount["schema"] == "motus.camera_mount/1"
    assert mount["mode"] == "dynamic"
    assert mount["topic"] == "/robot/camera_front/depth/body_mount"
    assert mount["parent_frame"] == "base_link"
    assert mount["origin"] == "ground_projected"
    assert mount["transform_direction"] == "body_from_camera"
    assert mount["child_frame"] == vendor["frame_id"]
    assert mount["accuracy_validated"] is False
    assert vendor["temporal_synchronization"] is False
    assert vendor["rgb_depth_capture_skew_ms"] is None


def test_missing_extrinsic_or_frame_refuses_start_without_io(rig):
    assert rig.plugin.dispatch("start", {})["state"] == "error"
    assert rig.nodes.front_depth_input is None
    rig.plugin.dispatch("config", {"camera_optical_from_cloud": IDENTITY})
    result = rig.plugin.dispatch("start", {})
    assert result["state"] == "error" and "cloud_frame_id" in result["message"]
    assert rig.nodes.front_depth_input is None


def test_config_is_atomic_persistent_and_rejects_invalid_values(rig):
    configure(rig)
    before = rig.path.read_bytes()
    for invalid in ({"rate_hz": True}, {"rate_hz": 10 ** 400}, {"max_depth_m": 100},
                    {"cloud_topic": "relative"}, {"unexpected": 1},
                    {"min_depth_m": 60}, {"camera_optical_from_cloud": [[1]]}):
        assert rig.plugin.dispatch("config", invalid)["state"] == "error"
        assert rig.path.read_bytes() == before
    loaded = module().FrontDepthPlugin({}, "robot", rig.nodes, config_path=rig.path)
    assert loaded.dispatch("info", {})["config"]["cloud_frame_id"] == "front_lidar"
    assert loaded.dispatch("info", {})["config"]["camera_optical_from_cloud"] == IDENTITY


def test_corrupt_saved_config_blocks_capture_until_repaired(rig, monkeypatch):
    monkeypatch.delenv("S10_FRONT_CAMERA_EXTRINSICS")
    rig.path.write_text("{")
    deployment = {"camera_front_depth": {"allow_standard_extrinsics": False}}
    plugin = module().FrontDepthPlugin(deployment, "robot", rig.nodes, config_path=rig.path)
    plugin.extrinsics_path = rig.extrinsics_path
    for _ in range(2):
        assert plugin.dispatch("start", {})["code"] == "CONFIGURATION_INVALID"
        plugin.dispatch("stop", {})
        assert plugin.dispatch("info", {})["error_code"] == "CONFIGURATION_INVALID"
    assert plugin.dispatch("config", {"rate_hz": 0})["state"] == "error"
    assert plugin.dispatch("config", {"instance_id": "saved-card"})["state"] == "error"
    assert rig.path.read_text() == "{"
    assert plugin.dispatch("start", {})["code"] == "CONFIGURATION_INVALID"
    assert rig.nodes.front_depth_input is None
    restored = plugin.dispatch("config", {"rate_hz": 2})
    assert restored["state"] == "configured"
    assert restored["config"]["allow_standard_extrinsics"] is False
    assert plugin.dispatch("start", {})["code"] == "CALIBRATION_MISSING"
    deployment_calibration(rig)
    reloaded = module().FrontDepthPlugin(deployment, "robot", rig.nodes, config_path=rig.path)
    reloaded.extrinsics_path = rig.extrinsics_path
    try:
        assert reloaded.dispatch("start", {})["state"] == "running"
    finally:
        reloaded.stop()


def test_persist_failure_does_not_apply_new_config(rig, monkeypatch):
    configure(rig)
    rig.plugin.dispatch("start", {})
    worker = rig.plugin._worker
    old = rig.plugin.dispatch("info", {})["config"]
    monkeypatch.setattr(module().os, "replace", lambda *a: (_ for _ in ()).throw(OSError("disk full")))
    result = rig.plugin.dispatch("config", {"cloud_frame_id": "different"})
    assert result["state"] == "error" and "disk full" in result["message"]
    assert rig.plugin.dispatch("info", {})["config"] == old
    assert rig.plugin._worker is worker and worker.is_alive()
    assert rig.nodes.front_depth_input is not None


def test_canvas_instance_transport_does_not_become_a_depth_setting(rig):
    from common.vendor_runtime import DriverBundle
    bundle = DriverBundle([rig.plugin])
    result = bundle.dispatch("camera_front_depth", {
        "action": "config", "instance_id": "canvas-depth-1",
        "cloud_topic": "/raw/front", "cloud_frame_id": "front_lidar",
        "camera_optical_from_cloud": json.dumps(IDENTITY),
    })
    assert result["state"] == "configured", result
    assert "instance_id" not in result["config"]
    assert "instance_id" not in json.loads(rig.path.read_text())["config"]
    assert bundle.dispatch("camera_front_depth", {
        "action": "start", "instance_id": "canvas-depth-1"})["state"] == "running"


def test_start_is_lazy_and_idempotent_keeps_receipt_stamp_and_metric_payload(rig, monkeypatch):
    configure(rig)
    rig.plugin.start()  # Bundle startup only advertises the card.
    assert rig.nodes.front_depth_input is None
    assert rig.plugin.dispatch("start", {})["state"] == "running"
    binding = rig.nodes.front_depth_input
    assert rig.plugin.dispatch("start", {})["state"] == "running"
    assert rig.nodes.front_depth_input is binding
    assert rig.nodes.front_depth_input[0] == "/raw/front"
    rig.receive(cloud())
    worker = rig.plugin._worker
    assert len(worker.jobs) == 1
    monkeypatch.setattr(module().time, "time_ns", lambda: (RECEIPT_STAMP[0] + 1) * 10**9)
    worker.complete()
    output = rig.publications[-1]
    assert output.format == "16UC1; compressedDepth zlib"
    assert output.header.frame_id == "s10_pro_camera_front_optical"
    assert (output.header.stamp.sec, output.header.stamp.nanosec) == RECEIPT_STAMP
    raw = zlib.decompress(output.data)
    assert len(raw) == 640 * 480 * 2
    values = struct.unpack("<307200H", raw)
    assert values.count(2000) == 1 and values.count(0) == 307199
    assert rig.plugin.dispatch("info", {})["stats"]["published"] == 1
    stats = rig.plugin.dispatch("info", {})["stats"]
    assert stats["last_source_stamp"] == [10, 123]
    assert stats["receive_to_enqueue_ms"] >= 0


@pytest.mark.parametrize("bad", [cloud(frame="map"), cloud(sec=0, nanosec=0),
                                  cloud(nanosec=1000000000), cloud(sec=True)])
def test_unexpected_frame_and_missing_or_malformed_stamp_are_rejected(rig, bad):
    configure(rig)
    rig.plugin.dispatch("start", {})
    rig.receive(bad)
    assert not rig.plugin._worker.jobs
    assert rig.plugin.dispatch("info", {})["stats"]["dropped"] == 1


def test_stop_and_config_discard_in_flight_results_and_do_not_close_shared_nodes(rig):
    configure(rig)
    rig.plugin.dispatch("start", {})
    old_callback, worker = rig.nodes.front_depth_input[1], rig.plugin._worker
    old_callback(cloud())
    assert rig.plugin.dispatch("stop", {})["state"] == "idle"
    worker.complete()
    assert not rig.publications and rig.nodes.front_depth_input is None
    rig.plugin.dispatch("start", {})
    old_callback(cloud(sec=11))  # A queued callback from the old session.
    assert not rig.plugin._worker.jobs
    rig.receive(cloud(sec=12))
    worker = rig.plugin._worker
    assert rig.plugin.dispatch("config", {"rate_hz": 4})["state"] == "configured"
    worker.complete()
    assert not rig.publications
    assert rig.plugin.dispatch("info", {})["state"] == "idle"


def test_camera_geometry_change_drops_old_result_and_blocks_raw_view(rig):
    configure(rig)
    rig.plugin.dispatch("start", {})
    rig.receive(cloud())
    worker = rig.plugin._worker
    rig.controller.configure("camera_front", {"undistort": False})
    worker.complete()
    assert not rig.publications
    assert rig.plugin.dispatch("info", {})["state"] == "error"
    rig.plugin.dispatch("stop", {})
    assert rig.plugin.dispatch("start", {})["state"] == "error"


def test_dead_worker_is_reported_and_start_can_recover(rig):
    configure(rig)
    rig.plugin.dispatch("start", {})
    old = rig.plugin._worker
    old.alive = False
    assert rig.plugin.dispatch("info", {})["state"] == "error"
    assert rig.plugin.dispatch("start", {})["state"] == "running"
    assert rig.plugin._worker is not old and rig.plugin._worker.is_alive()


def test_depth_publication_preserves_front_camera_error(rig):
    configure(rig)
    rig.plugin.dispatch("start", {})
    generation = rig.controller.generation("camera_front")
    rig.controller.record_error("camera_front", generation, "RTSP unavailable")
    rig.receive(cloud())
    rig.plugin._worker.complete()
    assert len(rig.publications) == 1
    assert rig.controller.status("camera_front")["error"] == "RTSP unavailable"
    # The existing RGB publication path still acknowledges camera recovery.
    rig.controller.publish_if_current("camera_front", generation, lambda: None)
    assert rig.controller.status("camera_front")["error"] is None


def test_geometry_change_at_publish_guard_records_drop_and_next_frame_recovers(rig, monkeypatch):
    configure(rig)
    rig.plugin.dispatch('start', {})
    callback = rig.receive
    callback(cloud())
    guard = rig.controller.publish_if_current

    def change_before_publish(*args, **kwargs):
        rig.controller.configure('camera_front', {'undistort': False})
        rig.controller.configure('camera_front', {'undistort': True})
        return guard(*args, **kwargs)

    monkeypatch.setattr(rig.controller, 'publish_if_current', change_before_publish)
    rig.plugin._worker.complete()
    info = rig.plugin.dispatch('info', {})
    assert not rig.publications
    assert info['stats']['dropped'] == 1
    assert info['stats']['published'] == 0
    assert 'geometry changed' in info['last_error']

    monkeypatch.setattr(rig.controller, 'publish_if_current', guard)
    rig.controller.configure('camera_front', {'undistort': True})
    future = time.monotonic() + .3
    monkeypatch.setattr(module().time, 'monotonic', lambda: future)
    callback(cloud(sec=11))
    rig.plugin._worker.complete()
    info = rig.plugin.dispatch('info', {})
    assert len(rig.publications) == 1
    assert info['stats']['published'] == 1 and info['stats']['dropped'] == 1
    assert info['state'] == 'running' and info['last_error'] is None


def test_repeated_backward_and_stale_source_work_is_not_published(rig, monkeypatch):
    configure(rig)
    rig.plugin.dispatch("start", {})
    callback = rig.receive
    callback(cloud())
    callback(cloud())
    callback(cloud(sec=9))
    assert len(rig.plugin._worker.jobs) == 1
    assert rig.plugin.dispatch("info", {})["stats"]["dropped"] == 2
    future = time.monotonic() + 4
    monkeypatch.setattr(module().time, "monotonic", lambda: future)
    rig.plugin._worker.complete()
    assert not rig.publications
    assert rig.plugin.dispatch("info", {})["last_error"] == "depth result is stale"


def _worker_with_constant_monocular_model(jobs, results):
    # Keep the actual spawned worker, projection and fusion. Only the external
    # neural model is an oracle; no engine download or GPU belongs in IPC tests.
    depth = module()
    class ConstantModel:
        def predict_mm(self, jpeg):
            assert jpeg == b'front-jpeg'
            return struct.pack('<H', 2000) * (640 * 480)
    depth.MonocularDepth = ConstantModel
    depth._project_worker(jobs, results)


def test_real_worker_reports_bad_layout_then_completes_depth_and_closes(monkeypatch):
    depth = module()
    monkeypatch.setattr(depth, '_project_worker', _worker_with_constant_monocular_model)
    received, failures = [], []
    ready, failed = threading.Event(), threading.Event()

    def on_result(context, packet, stats):
        received.append((context, packet, stats))
        ready.set()

    def on_error(context, reason):
        failures.append(reason)
        failed.set()

    message = cloud()
    points = [((x - 320) * .02, (y - 240) * .02, 2)
              for y in range(60, 421, 24) for x in range(60, 581, 24)]
    message.width, message.row_step = len(points), len(points) * 12
    message.data = b''.join(struct.pack('<fff', *p) for p in points)
    source = {key: getattr(message, key) for key in
              ("width", "height", "point_step", "row_step", "is_bigendian", "data")}
    source["fields"] = [(f.name, f.offset, f.datatype, f.count) for f in message.fields]
    job = {"generation": 1, "camera_generation": 0, "stamp": RECEIPT_STAMP, "source_stamp": (10, 123),
           "received_monotonic": time.monotonic(), "cloud": source,
           "jpeg": b'front-jpeg', "rgb_received_monotonic": time.monotonic(),
           "K": [100, 0, 320, 0, 100, 240, 0, 0, 1], "transform": IDENTITY,
           "min_depth_m": .1, "max_depth_m": 50.}
    worker = depth.DepthWorker(on_result, on_error)
    try:
        worker.start()
        assert worker.submit({**job, "cloud": {**source, "data": b""}})
        assert failed.wait(5), "worker did not report malformed point layout"
        assert len(failures) == 1 and "truncated" in failures[0]
        assert worker.submit(job)
        assert ready.wait(5), "worker did not return depth"
        context, packet, stats = received[0]
        assert context["stamp"] == RECEIPT_STAMP and context["source_stamp"] == (10, 123)
        assert "cloud" not in context
        assert isinstance(packet, bytes)
        raw = zlib.decompress(packet)
        assert len(raw) == 640 * 480 * 2
        assert struct.unpack_from("<H", raw, (240 * 640 + 320) * 2)[0] == 2000
        assert struct.unpack_from("<H", raw, (240 * 640 + 322) * 2)[0] == 2000
        assert struct.unpack_from("<H", raw, (240 * 640 + 325) * 2)[0] == 2000
        assert stats["worker_wait_ms"] >= 0
        assert stats["source_points"] == len(points)
        assert stats["sample_points"] == stats["valid_pixels"] == len(points)
        assert stats["filled_pixels"] == 0 and stats["fill_conflicts"] == 0
        assert stats["measured_coverage"] <= stats["filled_coverage"]
        assert stats['output_coverage'] == 1.0
        assert stats['monocular_pixels'] == 640 * 480 - len(points)
        assert set(struct.unpack('<307200H', raw)) == {2000}
    finally:
        worker.close()
    assert not worker.is_alive()


def _wait_for(predicate):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        if predicate():
            return True
        threading.Event().wait(.01)
    return False


def _worker_with_blocked_first_job(jobs, results):
    first = jobs.get()
    Path(first["started"]).touch()
    if not _wait_for(Path(first["release"]).exists):
        return
    results.put((first["frame"], b"", {}, None))
    while (job := jobs.get()) is not None:
        results.put((job["frame"], b"", {}, None))


def test_busy_worker_keeps_latest_pending_frame_during_input_transfer(monkeypatch, tmp_path):
    depth = module()
    monkeypatch.setattr(depth, "_project_worker", _worker_with_blocked_first_job)
    started, release = tmp_path / "started", tmp_path / "release"
    release_pickle = threading.Event()
    received = []

    class DelayedFrame:
        def __reduce__(self):
            release_pickle.wait(5)
            return dict, ({"frame": 2},)

    worker = depth.DepthWorker(lambda frame, *_: received.append(frame), lambda *_: None)
    try:
        worker.start()
        assert worker.submit({"frame": 1, "started": str(started), "release": str(release)})
        assert _wait_for(started.exists)
        assert worker.submit(DelayedFrame())
        assert worker.submit({"frame": 3})
        release_pickle.set()
        release.touch()
        assert _wait_for(lambda: len(received) >= 2)
        assert received == [1, 3]
    finally:
        release_pickle.set()
        release.touch()
        worker.close()


def _process_alive(worker):
    try:
        return worker._process.is_alive()
    except ValueError:  # Process.close() released the already-reaped child.
        return False


def _cleanup_faulted_worker(worker):
    # Keep a failing regression from leaking the intentionally damaged worker.
    if _process_alive(worker):
        worker._process.kill()
        worker._process.join(2)
    worker._closed.set()
    worker._results._writer.close()
    worker._collector.join(2)
    worker._jobs._reader.close()
    for channel in (worker._jobs, worker._results):
        channel.cancel_join_thread()
        channel.close()
        if channel._thread is not None:
            channel._thread.join(2)
        channel._writer.close()
        channel._reader.close()


def _partial_result_and_exit(jobs, results):
    # Model a child killed after the pickle frame header and before its body.
    os.write(results._writer.fileno(), struct.pack("!i", 4096) + b"partial")


def test_worker_close_reaps_suspended_child():
    worker = module().DepthWorker(lambda *a: None, lambda *a: None)
    worker.start()
    try:
        os.kill(worker._process.pid, signal.SIGSTOP)
        worker.close()
        assert not _process_alive(worker)
        assert not worker._collector.is_alive()
    finally:
        _cleanup_faulted_worker(worker)


def test_worker_close_releases_feeder_after_killed_large_transfer():
    worker = module().DepthWorker(lambda *a: None, lambda *a: None)
    worker.start()

    def child_is_receiving():
        acquired = worker._jobs._rlock.acquire(block=False)
        if acquired:
            worker._jobs._rlock.release()
        return not acquired

    try:
        assert _wait_for(child_is_receiving)
        os.kill(worker._process.pid, signal.SIGSTOP)
        assert worker.submit({"payload": b"x" * (32 * 1024 * 1024)})
        assert _wait_for(lambda: worker._jobs._reader.poll(0))
        worker._process.kill()
        worker._process.join(2)
        feeder = worker._jobs._thread
        worker.close()
        assert not feeder.is_alive()
        assert worker._jobs._reader.closed and worker._jobs._writer.closed
        assert not worker._collector.is_alive()
    finally:
        _cleanup_faulted_worker(worker)


def test_worker_close_releases_collector_after_partial_result(monkeypatch):
    monkeypatch.setattr(module(), "_project_worker", _partial_result_and_exit)
    worker = module().DepthWorker(lambda *a: None, lambda *a: None)
    worker.start()
    try:
        worker._process.join(5)
        assert worker._process.exitcode == 0
        worker.close()
        assert not worker._collector.is_alive()
        assert worker._results._reader.closed and worker._results._writer.closed
    finally:
        _cleanup_faulted_worker(worker)


def test_output_config_keeps_projection_worker_and_encoder_latency_fix():
    text = (DRIVER / "Dockerfile").read_text()
    assert "front_depth.py" in text and "depth_projection.py" in text
    from deep_robotics.s10_pro.undistortion import raw_command
    cmd = raw_command()
    assert cmd[cmd.index("-threads") + 1] == "1"

def test_only_filled_stream_uses_original_topic_receipt_stamp_and_estimated_provenance(rig):
    from deep_robotics.s10_pro.depth_projection import project_depth, fill_depth_holes
    configure(rig)
    assert rig.plugin.dispatch("start", {})["state"] == "running"
    message = cloud()
    message.width, message.row_step = 2, 24
    message.data = struct.pack("<ffffff", 0, 0, 2, .025, 0, 2)
    rig.receive(message)
    job = rig.plugin._worker.jobs[0]
    raw, _ = project_depth(job["cloud"], job["K"], job["transform"])
    filled, _ = fill_depth_holes(raw)
    rig.plugin._worker.complete()
    assert len(rig.publications) == 1
    estimate = rig.publications[0]
    assert estimate.data == filled
    assert zlib.decompress(estimate.data) != zlib.decompress(raw)
    assert (estimate.header.stamp.sec, estimate.header.stamp.nanosec) == RECEIPT_STAMP
    info = rig.plugin.dispatch("info", {})
    assert info["stats"]["filled_pixels"] > 0
    assert [entry["topic"] for entry in info["topic_out"]] == ["/robot/camera_front/depth"]
    assert len(info["camera_info"]) == 1
    assert [entry[1] for entry in rig.publishers] == [
        "/robot/camera_front/depth", "/robot/camera_front/depth/body_mount"]
    filled_info = info["camera_info"][0]
    assert filled_info["topic"] == "/robot/camera_front/depth"
    assert filled_info["vendor"]["hole_filling"] is True
    assert filled_info["vendor"]["depth_aligned_to_rgb"] is False
    assert filled_info["vendor"]["interpolated_pixels_are_measured"] is False
    assert not filled_info["vendor"].get("raw_depth_topic")


def test_stopped_depth_card_cannot_publish_late_filled_result(rig):
    from deep_robotics.s10_pro.depth_projection import project_depth, fill_depth_holes
    configure(rig)
    rig.plugin.dispatch("start", {})
    rig.receive(cloud())
    job = rig.plugin._worker.jobs[0]
    raw, stats = project_depth(job["cloud"], job["K"], job["transform"])
    filled, _ = fill_depth_holes(raw)
    rig.plugin.dispatch("stop", {})
    rig.plugin._receive_result(job, filled, stats)
    assert rig.publications == []


@pytest.mark.parametrize('processing_error', ['rgb', 'worker'])
def test_dds_timeout_recovers_independently_of_processing_errors(rig, monkeypatch, processing_error):
    configure(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, 'monotonic', lambda: clock[0])
    frame = rig.nodes.front_camera_frame
    assert rig.plugin.dispatch('start', {})['state'] == 'running'
    if processing_error == 'rgb':
        rig.nodes.front_camera_frame = lambda: None
    rig.receive(cloud())
    if processing_error == 'worker':
        worker = rig.plugin._worker
        worker.on_error(worker.jobs[0], 'insufficient LiDAR references')
    rig.nodes.front_camera_frame = frame
    clock[0] += 4
    rig.timers[0].callback()
    rig.receive(cloud(sec=11))
    rig.plugin._worker.complete()
    assert rig.plugin.dispatch('info', {})['stats']['published'] == 1


def test_invalid_dds_packet_does_not_mask_subsequent_publisher_loss(rig, monkeypatch):
    configure(rig)
    clock = [100.]
    monkeypatch.setattr(module().time, 'monotonic', lambda: clock[0])
    rig.plugin.dispatch('start', {})
    rig.receive(cloud(frame='map'))
    clock[0] += 4
    rig.timers[0].callback()
    assert rig.plugin.dispatch('info', {})['error_code'] == 'CLOUD_PUBLISHER_UNAVAILABLE'


def test_depth_and_display_share_robot_dds_subscription_through_outage(rig, s10_ros, monkeypatch):
    device, ros2 = s10_ros
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    nodes = device.S10Nodes(config, "robot", ros2)
    nodes.camera_undistortion = rig.controller
    nodes.front_camera_frame = rig.nodes.front_camera_frame
    nodes.robot_executor_status = rig.nodes.robot_executor_status
    nodes.robot.create_timer = rig.nodes.robot.create_timer
    nodes.robot.destroy_timer = rig.nodes.robot.destroy_timer
    nodes.robot.get_publishers_info_by_topic = rig.nodes.robot.get_publishers_info_by_topic
    deployment_calibration(rig)
    depth = module().FrontDepthPlugin(config, "robot", nodes, config_path=rig.path)
    callbacks = dict(nodes.robot.subscriptions)
    clock = [100.]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    assert depth.dispatch("start", {})["state"] == "running"
    assert nodes.robot.subscriptions == callbacks
    rendered = nodes.lidar_publishers["lidar_cloud"].messages
    frames = nodes.bridge.publishers["camera_front_depth"].messages
    raw = callbacks["/LIDAR/POINTS"]
    aligned = callbacks["/ALIGNED_POINTS"]
    aligned(cloud(frame="lidar_link"))
    assert len(rendered) == 1 and not depth._worker.jobs
    raw(cloud(frame="lidar_link"))
    depth._worker.complete()
    assert len(frames) == 1 and len(rendered) == 1

    clock[0] += 4
    aligned(cloud(sec=11, frame="lidar_link"))
    rig.timers[-1].callback()
    # A late worker notification must not clear or mask the DDS outage.
    depth._worker.on_error(depth._worker.jobs[0], "late projection error")
    depth._worker.complete()
    info = depth.dispatch("info", {})
    assert info["state"] == "error" and info["error_code"] == "CLOUD_PUBLISHER_UNAVAILABLE"
    assert len(frames) == 1 and len(rendered) == 2
    rig.wall_ns[0] += 2 * 10**9
    raw(cloud(sec=12, frame="lidar_link"))
    depth._worker.complete()
    info = depth.dispatch("info", {})
    assert info["state"] == "running" and info["input"]["state"] == "live"
    assert info["stats"]["last_source_stamp"] == [12, 123] and len(frames) == 2
    assert frames[-1].format == "16UC1; compressedDepth zlib"
    depth.stop()
    clock[0] += 4
    raw(cloud(sec=13, frame="lidar_link"))
    assert nodes.robot.subscriptions == callbacks
    assert len(rendered) == 3 and len(frames) == 2


def test_worker_coalesces_full_result_queue_without_dying(monkeypatch):
    depth = module()
    monkeypatch.setattr(depth, '_project_worker', _worker_with_constant_monocular_model)
    received, failures = [], []
    first_entered, release_first, final_ready = threading.Event(), threading.Event(), threading.Event()

    def on_result(context, packet, stats):
        received.append(context["source_stamp"])
        if context["source_stamp"] == (10, 1):
            first_entered.set()
            assert release_first.wait(5), "test did not release first callback"
        elif context["source_stamp"] == (10, 4):
            final_ready.set()

    def on_error(context, reason):
        failures.append((context["source_stamp"], reason))

    message = cloud()
    points = [((x - 320) * .02, (y - 240) * .02, 2)
              for y in range(60, 421, 24) for x in range(60, 581, 24)]
    message.width, message.row_step = len(points), len(points) * 12
    message.data = b''.join(struct.pack('<fff', *p) for p in points)
    source = {key: getattr(message, key) for key in
              ("width", "height", "point_step", "row_step", "is_bigendian", "data")}
    source["fields"] = [(f.name, f.offset, f.datatype, f.count) for f in message.fields]

    def make_job(nsec):
        return {"generation": 1, "camera_generation": 0, "stamp": RECEIPT_STAMP, "source_stamp": (10, nsec),
                "received_monotonic": time.monotonic(), "cloud": source,
                "jpeg": b'front-jpeg', "rgb_received_monotonic": time.monotonic(),
                "K": [100, 0, 320, 0, 100, 240, 0, 0, 1], "transform": IDENTITY,
                "min_depth_m": .1, "max_depth_m": 50.}

    worker = depth.DepthWorker(on_result, on_error)
    try:
        worker.start()
        assert worker.submit(make_job(1))
        assert first_entered.wait(5), "first result did not enter callback"
        # Fill the 1-slot result queue while on_result is blocked, then complete another job.
        assert worker.submit(make_job(2))
        assert _wait_for(lambda: worker._jobs.empty())
        assert worker.submit(make_job(3))
        assert _wait_for(lambda: worker._jobs.empty())
        release_first.set()
        assert _wait_for(lambda: len(received) >= 2)
        assert worker.is_alive(), "worker exited after full result queue"
        assert not failures, failures
        assert worker.submit(make_job(4))
        assert final_ready.wait(5), "worker stopped delivering results after backpressure"
        assert (10, 4) in received
    finally:
        release_first.set()
        worker.close()


def test_lidar_clock_map_preserves_source_cadence_and_drops_bad_frames_without_reset():
    depth = module()
    cmap = depth._LidarClockMap()
    t0_src = 1_796_792_700_000_000_000
    t0_rx = 1_796_792_568_750_000_000
    m0 = cmap.map_ns(t0_src, t0_rx)
    assert m0 == t0_rx
    m1 = cmap.map_ns(t0_src + 200_000_000, t0_rx + 212_000_000)
    assert m1 == t0_rx + 200_000_000
    for bad_src, bad_rx in (
        (t0_src + 200_000_000, t0_rx + 400_000_000),
        (t0_src + 100_000_000, t0_rx + 400_000_000),
        (t0_src + 5_000_000_000, t0_rx + 400_000_000),
        (t0_src + 400_000_000, t0_rx + 5_000_000_000),
    ):
        with pytest.raises(ValueError):
            cmap.map_ns(bad_src, bad_rx)
    m2 = cmap.map_ns(t0_src + 400_000_000, t0_rx + 405_000_000)
    assert m2 == t0_rx + 400_000_000

    # A slow first SSH frame (+120 ms startup delay) tightens downward on normal frames
    # instead of permanently rejecting the rest of the session.
    slow_first = depth._LidarClockMap()
    base_rx = t0_rx
    assert slow_first.map_ns(t0_src, base_rx + 120_000_000) == base_rx + 120_000_000
    assert slow_first.map_ns(t0_src + 200_000_000, base_rx + 200_000_000) == base_rx + 200_000_000
    assert slow_first.map_ns(t0_src + 400_000_000, base_rx + 408_000_000) == base_rx + 400_000_000


def test_ground_body_from_camera_matches_standing_floor_and_is_rigid():
    import math
    import numpy as np
    depth = module()
    record = json.loads((DRIVER / "resource/calibration/s10_pro_standard_front.json").read_text())
    mat = np.asarray(depth._ground_body_from_camera(
        record["camera_optical_from_cloud"],
        height_m=0.3944,
        roll_rad=math.radians(2.443),
        pitch_rad=math.radians(-0.164),
    ), dtype=float)
    assert mat.shape == (4, 4)
    assert np.allclose(mat[3], [0, 0, 0, 1], atol=1e-9)
    assert np.allclose(mat[:3, :3].T @ mat[:3, :3], np.eye(3), atol=1e-6)
    assert math.isclose(np.linalg.det(mat[:3, :3]), 1.0, abs_tol=1e-6)
    assert mat[0, 3] == pytest.approx(0.27065, abs=0.005)
    assert mat[2, 3] == pytest.approx(0.4411, abs=0.005)
    p_opt = np.array([0.0, 0.4427, 2.0, 1.0])
    p_ground = mat @ p_opt
    assert abs(p_ground[2]) < 0.02


def test_dynamic_body_mount_publishes_paired_available_unavailable_and_rotates_epoch(rig):
    deployment_calibration(rig)
    start_info = rig.plugin.dispatch("start", {})
    vendor = start_info["camera_info"][0]["vendor"]
    mount_decl = vendor["body_mount"]
    epoch_1 = mount_decl["epoch"]
    assert epoch_1
    assert mount_decl["origin"] == "ground_projected"
    assert mount_decl["parent_frame"] == "base_link"

    rig.receive(cloud(sec=10, nanosec=123, frame="lidar_link"))
    rig.plugin._worker.complete()
    assert len(rig.publications) == 1 and len(rig.mount_publications) == 1
    depth_msg = rig.publications[0]
    depth_stamp_ns = depth_msg.header.stamp.sec * 10**9 + depth_msg.header.stamp.nanosec
    mount_payload = json.loads(rig.mount_publications[0].data)
    assert mount_payload["status"] == "available"
    assert mount_payload["stamp_ns"] == depth_stamp_ns
    assert mount_payload["stamp_source"] == "measurement"
    assert mount_payload["clock_id"] == vendor["clock_id"]
    for key in ("schema", "mode", "length_unit", "transform_direction",
                "parent_frame", "origin", "child_frame", "epoch", "version"):
        assert mount_payload[key] == mount_decl[key]
    assert mount_payload["accuracy_validated"] is False
    assert rig.plugin.dispatch("info", {})["body_mount_status"] == "available"

    rig.nodes.body_pose_sample = lambda source_stamp_ns=None, max_age_s=1.0: None
    rig.plugin._last_submit = float("-inf")
    rig.receive(cloud(sec=11, nanosec=123, frame="lidar_link"))
    assert len(rig.plugin._worker.jobs) == 2
    rig.plugin._worker.complete()
    assert len(rig.mount_publications) == 2
    unavail = json.loads(rig.mount_publications[1].data)
    assert unavail["status"] == "unavailable"
    assert "matrix" not in unavail
    assert unavail["stamp_ns"] == depth_stamp_ns + 10**9
    assert rig.plugin.dispatch("info", {})["body_mount_status"] == "unavailable"

    rig.plugin.dispatch("stop", {})
    epoch_2 = rig.plugin.dispatch("start", {})["camera_info"][0]["vendor"]["body_mount"]["epoch"]
    assert epoch_2 != epoch_1


def test_device_imu_roll_pitch_and_body_pose_sample(s10_ros, monkeypatch):
    import math
    device, ros2 = s10_ros
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    nodes = device.S10Nodes(config, "robot", ros2)
    now = [100.0]
    monkeypatch.setattr(device.time, "monotonic", lambda: now[0])

    assert nodes.body_pose_sample() is None

    imu_msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1000, nanosec=0)),
        orientation=SimpleNamespace(x=0.0147057, y=-0.0155029, z=-0.6776717, w=0.7350541),
        angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        linear_acceleration=SimpleNamespace(x=0.02, y=0.445, z=9.82),
    )
    nodes._forward_imu(imu_msg)
    loco_msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1000, nanosec=0)),
        data=SimpleNamespace(
            vel_x=0.0, vel_y=0.0, vel_yaw=0.0, height=0.3944,
            motion_state=SimpleNamespace(state=17), gait_state=SimpleNamespace(gait=4097),
        ),
    )
    nodes._forward_loco_state(loco_msg)

    pose = nodes.body_pose_sample(source_stamp_ns=1000 * 10**9)
    assert pose is not None
    assert pose["height_m"] == pytest.approx(0.3944, abs=1e-4)
    assert math.degrees(pose["roll_rad"]) == pytest.approx(2.443, abs=0.05)
    assert math.degrees(pose["pitch_rad"]) == pytest.approx(-0.164, abs=0.05)

    now[0] += 1.5
    assert nodes.body_pose_sample(source_stamp_ns=1000 * 10**9, max_age_s=1.0) is None

    assert device._imu_roll_pitch({
        "orientation_x": 1.0, "orientation_y": 0.0, "orientation_z": 0.0, "orientation_w": 0.0
    }) is None


def test_lidar_clock_map_re_anchors_after_a_source_clock_reset():
    """A restarted LiDAR publisher must not end the depth stream for good.

    The source clock goes backwards and stays there, so with the anchored
    offset kept every later cloud raises the same way: depth stops being
    published until somebody restarts the card, and the source watchdog stays
    quiet because clouds are still arriving.
    """
    depth = module()
    cmap = depth._LidarClockMap()
    t0_src, t0_rx = 10_000_000_000, 1_796_788_000_000_000_000
    assert cmap.map_ns(t0_src, t0_rx) == t0_rx

    # The publisher restarts: source time falls back to near zero and keeps going.
    for index in range(cmap._MAX_CONSECUTIVE_FAULTS):
        with pytest.raises(ValueError):
            cmap.map_ns(100_000_000 * (index + 1), t0_rx + 100_000_000 * (index + 1))
    assert cmap.re_anchors == 1
    assert cmap.faults == cmap._MAX_CONSECUTIVE_FAULTS

    # Re-anchored on the restarted clock, and monotonic from there.
    resumed_rx = t0_rx + 2_000_000_000
    assert cmap.map_ns(1_100_000_000, resumed_rx) == resumed_rx
    assert cmap.map_ns(1_200_000_000, resumed_rx + 100_000_000) == resumed_rx + 100_000_000


def test_lidar_clock_map_drops_one_late_cloud_without_re_anchoring():
    """Re-anchoring on a single late cloud would bake its delay into every stamp."""
    depth = module()
    cmap = depth._LidarClockMap()
    t0_src, t0_rx = 10_000_000_000, 1_796_788_000_000_000_000
    assert cmap.map_ns(t0_src, t0_rx) == t0_rx

    with pytest.raises(ValueError):
        cmap.map_ns(t0_src + 100_000_000, t0_rx + 5_000_000_000)
    assert cmap.re_anchors == 0 and cmap.consecutive_faults == 1
    # The offset is untouched, so the next on-time cloud maps against it.
    assert cmap.map_ns(t0_src + 200_000_000, t0_rx + 205_000_000) == t0_rx + 200_000_000
    assert cmap.consecutive_faults == 0


def test_front_depth_info_reports_clock_faults_and_re_anchors(rig):
    deployment_calibration(rig)
    rig.plugin.dispatch("start", {})
    stats = rig.plugin.dispatch("info", {})["stats"]
    assert stats["clock_faults"] == 0 and stats["clock_re_anchors"] == 0

    rig.receive(cloud(sec=10, nanosec=123, frame="lidar_link"))
    rig.plugin._worker.complete()
    # A repeated source stamp is dropped and counted where an operator can see it.
    rig.plugin._last_submit = float("-inf")
    rig.receive(cloud(sec=10, nanosec=123, frame="lidar_link"))
    stats = rig.plugin.dispatch("info", {})["stats"]
    assert stats["clock_re_anchors"] == 0 and stats["dropped"] == 1
    assert rig.plugin.dispatch("info", {})["error_code"] == "INVALID_CLOUD"

    # A publisher that restarted keeps sending from behind the last stamp. The
    # card re-anchors instead of rejecting every cloud until someone restarts it.
    for second in range(2, 2 + 10):
        rig.plugin._last_submit = float("-inf")
        rig.receive(cloud(sec=second, nanosec=0, frame="lidar_link"))
    assert rig.plugin.dispatch("info", {})["stats"]["clock_re_anchors"] == 1
    rig.plugin._last_submit = float("-inf")
    rig.receive(cloud(sec=13, nanosec=0, frame="lidar_link"))
    rig.plugin._worker.complete()
    assert len(rig.publications) == 2


def test_ground_body_from_camera_pins_the_attitude_convention_off_level():
    """Pin the roll/pitch convention where it is actually distinguishable.

    `test_ground_body_from_camera_matches_standing_floor_and_is_rigid` checks a
    near-level standing pose (roll 2.44 deg, pitch -0.16 deg), and so does the
    on-robot LiDAR ground-plane check behind this transform -- at that attitude
    flipping both signs moves the floor ray by 13 mm, inside any tolerance a
    standing measurement can set, so neither pins the convention. At a walking
    attitude it is the whole story: the same ray moves +-0.24 m, and Navi drops
    ground pixels at `body_z > 0.20 m`, so a flipped sign turns the floor two
    metres ahead into an obstacle exactly while the robot walks.

    This locks in the convention the implementation uses (IMU roll/pitch are
    the body's attitude, and the transform rotates the camera ray back onto the
    level ground frame). It does not prove the sign matches this robot's IMU --
    that needs a non-level on-robot check, which is why the declaration still
    carries `accuracy_validated: false`.
    """
    import math
    import numpy as np
    depth = module()
    record = json.loads((DRIVER / "resource/calibration/s10_pro_standard_front.json").read_text())
    floor_ray = np.array([0.0, 0.4427, 2.0, 1.0])     # the standing floor ray, 2 m ahead

    def floor_height(roll_deg, pitch_deg):
        mat = np.asarray(depth._ground_body_from_camera(
            record["camera_optical_from_cloud"], height_m=0.3944,
            roll_rad=math.radians(roll_deg), pitch_rad=math.radians(pitch_deg)), dtype=float)
        assert np.allclose(mat[:3, :3].T @ mat[:3, :3], np.eye(3), atol=1e-6)
        return (mat @ floor_ray)[2]

    # Rolled left and pitched down by this much, the ray leaves the ground
    # plane by more than Navi's 0.20 m filter -- with this sign, and with the
    # opposite sign it leaves it the other way.
    assert floor_height(8.0, -6.0) == pytest.approx(0.2418, abs=0.002)
    assert floor_height(-8.0, 6.0) == pytest.approx(-0.2329, abs=0.002)
