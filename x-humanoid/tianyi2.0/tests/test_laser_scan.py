"""Unit tests for Tianyi 2.0 LaserScanPlugin (motus.scan/1 + sensor/pointcloud)."""

import math
import struct
import types

from test_camera_lifecycle import _Ros2, device as DEV


def test_laser_scan_plugin_prefix_unknown_action_and_lifecycle():
    assert DEV.LaserScanPlugin.PREFIX == "laser_scan"
    slamtec = types.SimpleNamespace(get_laser_scan=lambda: None)
    plugin = DEV.LaserScanPlugin({}, "nvidia_desktop", _Ros2(), slamtec)

    tool = plugin.get_tool()
    assert tool["multiInstance"] is False
    assert [t["format"] for t in tool["topic_out"]] == ["sensor/pointcloud"]
    assert tool["topic_out"][0]["topic"] == "/nvidia_desktop/state/laser_scan/points"

    packed = plugin._pack_pointcloud([
        {"angle": 0.0, "distance": 2.0, "valid": True},
        {"angle": math.pi / 2, "distance": 1.5, "valid": True},
        {"angle": 0.5, "distance": 1.0, "valid": False},
        {"angle": 0.25, "distance": 1.0},  # missing valid key must fail closed
    ])
    step, count = struct.unpack_from("<II", packed, 0)
    assert (step, count) == (12, 2)
    x0, y0, z0 = struct.unpack_from("<fff", packed, 8)
    x1, y1, z1 = struct.unpack_from("<fff", packed, 20)
    assert math.isclose(x0, 2.0, abs_tol=1e-5) and math.isclose(y0, 0.0, abs_tol=1e-5)
    assert z0 == 0.0
    assert math.isclose(x1, 0.0, abs_tol=1e-5) and math.isclose(y1, 1.5, abs_tol=1e-5)
    assert z1 == 0.0

    assert plugin.dispatch("unknown_verb", {}) is None
    info = plugin.dispatch("info", {})
    assert info["state"] == "idle"
    assert [t["format"] for t in info["topic_out"]] == ["sensor/pointcloud"]
    # Without explicit mount_to_base config, default must fail closed as unverified.
    assert info["scan_interface"]["mount_to_base"]["source"] == "unverified"
    assert "stamp_source" not in info["scan_interface"]
    assert plugin.dispatch("start", {})["state"] == "running"
    assert plugin.dispatch("stop", {})["state"] == "idle"


def test_laser_scan_plugin_applies_nonzero_mount_once_and_advertises_identity_residual():
    slamtec = types.SimpleNamespace(get_laser_scan=lambda: None)
    configured = DEV.LaserScanPlugin(
        {"mount_to_base": {"x": 0.15, "y": -0.05, "yaw": math.pi / 2, "source": "measured"}},
        "nvidia_desktop", _Ros2(), slamtec,
    )
    packed = configured._pack_pointcloud([
        {"angle": 0.0, "distance": 1.0, "valid": True},
    ])
    step, count = struct.unpack_from("<II", packed, 0)
    assert (step, count) == (12, 1)
    x, y, z = struct.unpack_from("<fff", packed, 8)
    # angle=0 + yaw=pi/2 => (0, 1.0) + (0.15, -0.05) = (0.15, 0.95) in base_link.
    assert math.isclose(x, 0.15, abs_tol=1e-5)
    assert math.isclose(y, 0.95, abs_tol=1e-5)
    assert z == 0.0

    iface = configured.dispatch("info", {})["scan_interface"]
    assert iface["frame_id"] == "base_link"
    # Published points are already in base_link; residual mount must be identity
    # so consumers never apply a non-zero transform twice, while preserving provenance.
    assert iface["mount_to_base"] == {"x": 0.0, "y": 0.0, "yaw": 0.0, "source": "measured"}


def test_laser_scan_stop_then_start_while_poll_blocked_does_not_leak_old_thread():
    import threading

    entered_first = threading.Event()
    release_first = threading.Event()
    calls_by_thread: dict[int, int] = {}
    lock = threading.Lock()
    first_tid = [None]

    def get_laser_scan():
        tid = threading.get_ident()
        with lock:
            calls_by_thread[tid] = calls_by_thread.get(tid, 0) + 1
            is_first = first_tid[0] is None
            if is_first:
                first_tid[0] = tid
        if is_first:
            entered_first.set()
            release_first.wait(timeout=2.0)
        return {"laser_points": [{"angle": 0.0, "distance": 1.0, "valid": True}]}

    slamtec = types.SimpleNamespace(get_laser_scan=get_laser_scan)
    plugin = DEV.LaserScanPlugin({"poll_hz": 20.0}, "nvidia_desktop", _Ros2(), slamtec)
    published = []
    plugin._points_pub = types.SimpleNamespace(publish=published.append)

    plugin.start()
    assert entered_first.wait(timeout=1.0)
    old_thread = plugin._thread

    # Stop while first poll is blocked, then immediately start a fresh poller.
    stop_thread = threading.Thread(target=plugin.stop, daemon=True)
    stop_thread.start()
    # Wait briefly for stop() to flip _stop_event, then start() a new thread
    # before releasing the blocked first poll.
    stop_thread.join(timeout=0.05)
    plugin.start()
    new_thread = plugin._thread
    assert new_thread is not old_thread

    release_first.set()
    old_thread.join(timeout=1.0)
    assert not old_thread.is_alive()
    assert calls_by_thread[first_tid[0]] == 1

    plugin.stop()
    stop_thread.join(timeout=1.0)


def test_laser_scan_poll_loop_counts_and_recovers_from_errors(monkeypatch):
    import sys
    import threading

    class _FakeArrayMsg:
        def __init__(self):
            self.data = None

    fake_std = types.ModuleType("std_msgs")
    fake_std_msg = types.ModuleType("std_msgs.msg")
    fake_std_msg.UInt8MultiArray = _FakeArrayMsg
    monkeypatch.setitem(sys.modules, "std_msgs", fake_std)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", fake_std_msg)

    calls = [0]
    done = threading.Event()

    def get_laser_scan():
        calls[0] += 1
        if calls[0] == 1:
            raise RuntimeError("slamtec unreachable")
        if calls[0] == 2:
            return {"error": "http 503"}
        done.set()
        return {"laser_points": [{"angle": 0.0, "distance": 1.2, "valid": True}]}

    slamtec = types.SimpleNamespace(get_laser_scan=get_laser_scan)
    plugin = DEV.LaserScanPlugin({"poll_hz": 20.0}, "nvidia_desktop", _Ros2(), slamtec)
    published = []
    plugin._points_pub = types.SimpleNamespace(publish=published.append)

    plugin.start()
    assert done.wait(timeout=2.0)
    plugin.stop()

    info = plugin.dispatch("info", {})
    assert info["publish_errors"] == 2
    assert info["last_error"] == ""
    assert len(published) >= 1

    # Missing publisher must surface an error rather than silently succeeding.
    unpub_done = threading.Event()
    unpub_slamtec = types.SimpleNamespace(
        get_laser_scan=lambda: (
            unpub_done.set()
            or {"laser_points": [{"angle": 0.0, "distance": 1.0, "valid": True}]}
        )
    )
    unpub_plugin = DEV.LaserScanPlugin({"poll_hz": 20.0}, "nvidia_desktop", _Ros2(), unpub_slamtec)
    unpub_plugin._points_pub = None
    unpub_plugin.start()
    assert unpub_done.wait(timeout=2.0)
    unpub_plugin.stop()
    unpub_info = unpub_plugin.dispatch("info", {})
    assert unpub_info["publish_errors"] >= 1
    assert "unavailable" in unpub_info["last_error"]


def test_slamtec_get_laser_scan_uses_short_timeout(monkeypatch):
    import nav_client

    seen = []

    class _FakeResp:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def read(self):
            return b'{"laser_points": []}'

    def _fake_urlopen(req, timeout=None):
        seen.append((req.full_url, timeout))
        return _FakeResp()

    monkeypatch.setattr(nav_client.urllib.request, "urlopen", _fake_urlopen)
    client = nav_client.SlamtecClient("http://192.168.11.1:1448")
    assert client.get_laser_scan() == {"laser_points": []}
    assert client.get_pose() == {"laser_points": []}
    assert seen[0] == ("http://192.168.11.1:1448/api/core/system/v1/laserscan", nav_client._LASER_SCAN_TIMEOUT)
    assert nav_client._LASER_SCAN_TIMEOUT <= 0.5
    assert seen[1] == ("http://192.168.11.1:1448/api/core/slam/v1/localization/pose", nav_client._TIMEOUT)
