"""Offline unit tests for RobotEra Q5 Livox Mid-360 laser_scan (`motus.scan/1`)."""

from __future__ import annotations

import importlib.util
import math
import socket
import struct
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "robotera" / "q5_bundle"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _load_laser_scan():
    sys.path.insert(0, str(BUNDLE))
    try:
        spec = importlib.util.spec_from_file_location("q5_laser_scan_test", BUNDLE / "laser_scan.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules["q5_laser_scan_test"] = mod
        spec.loader.exec_module(mod)
        return mod
    finally:
        if str(BUNDLE) in sys.path:
            sys.path.remove(str(BUNDLE))


ls = _load_laser_scan()


# Real UDP replies captured verbatim from Beijing Q5 #010 Livox Mid-360 (192.168.8.165).
REAL_Q5_DISCOVERY_ACK = (
    b"\xaa\x000\x00\x01\x00\x00\x00\x00\x00\x01\x01\x00\x00\x00\x00\x00\x00"
    b"\x8a\xb7\xf4#E\x8f\x00\t47MCNAN0039879\x00\x00\xc0\xa8\x08\xa5$\xdb"
)
REAL_Q5_GETPARAM_ACK = bytes.fromhex(
    "aa0036000200000001010101000000000000f47e5b53eb8e"
    "000400000001000106000800c0a80864eddb00001a000100010680010001"
)


def _make_mid360_high_packet(points_mm_refl_tag: list[tuple[int, int, int, int, int]]) -> bytes:
    dot_num = len(points_mm_refl_tag)
    body = b"".join(struct.pack("<iiiBB", x, y, z, r, t) for x, y, z, r, t in points_mm_refl_tag)
    total_len = ls.LIVOX_ETH_HEADER_SIZE + len(body)
    header = struct.pack(
        "<BHHHHBBB12sIQ",
        0,                            # version
        total_len,                    # length
        1000,                         # time_interval (0.1 us)
        dot_num,                      # dot_num
        0,                            # udp_cnt
        0,                            # frame_cnt
        ls.PCL_TYPE_CARTESIAN_HIGH,   # data_type = 1
        0,                            # time_type
        b"\x00" * 12,                 # reserved
        0,                            # crc32 (unused by fast decoder)
        123456789,                    # timestamp
    )
    assert len(header) == ls.LIVOX_ETH_HEADER_SIZE
    return header + body


def test_livox_sdk2_crc_check_vectors_and_real_q5_captures():
    assert ls.crc16_ccitt_false(b"123456789") == 0x29B1
    assert ls.crc32_ieee(b"123456789") == 0xCBF43926

    # Verify parsing of real Beijing Q5 #010 discovery ACK.
    disc_frame = ls.parse_livox_cmd(REAL_Q5_DISCOVERY_ACK)
    assert disc_frame is not None
    assert disc_frame["cmd_id"] == ls.CMD_LIDAR_SEARCH
    assert disc_frame["cmd_type"] == ls.CMD_TYPE_ACK
    dev = ls.parse_detection_ack(disc_frame["payload"])
    assert dev == {
        "dev_type": 9,
        "sn": "47MCNAN0039879",
        "lidar_ip": "192.168.8.165",
        "cmd_port": 56100,
    }

    # Verify parsing of real Beijing Q5 #010 GetParam ACK.
    param_frame = ls.parse_livox_cmd(REAL_Q5_GETPARAM_ACK)
    assert param_frame is not None
    assert param_frame["cmd_id"] == ls.CMD_GET_PARAM
    ret_code, kvs = ls.parse_get_param_ack(param_frame["payload"])
    assert ret_code == 0
    assert kvs[ls.KEY_PCL_DATA_TYPE] == b"\x01"
    assert ls.decode_host_ip_cfg(kvs[ls.KEY_POINT_DATA_HOST_IP_CFG]) == ("192.168.8.100", 56301, 0)
    assert kvs[ls.KEY_WORK_MODE] == b"\x01"
    assert kvs[ls.KEY_CUR_WORK_STATE] == b"\x01"

    # Corrupted byte must fail CRC validation.
    bad = bytearray(REAL_Q5_DISCOVERY_ACK)
    bad[-1] ^= 0xFF
    assert ls.parse_livox_cmd(bytes(bad)) is None


def test_decode_pointcloud_packet_filters_noise_tags_and_zeros():
    pkt = _make_mid360_high_packet([
        (2000, -500, 300, 120, 0x00),   # valid primary return 0
        (1500, 1000, 200, 1, 0x00),     # valid low-reflectivity matte-black obstacle (refl=1 must NOT be dropped)
        (1500, 1000, 200, 90, 0x10),    # multi-return echo (bits [5:4]=01) -> dropped
        (1500, 1000, 200, 90, 0x20),    # multi-return echo (bits [5:4]=10) -> dropped
        (1000, 0, 100, 50, 0x01),       # spatial noise -> dropped
        (1000, 0, 100, 50, 0x04),       # intensity noise -> dropped
        (0, 0, 0, 0, 0x00),             # zero sentinel -> dropped
    ])
    pts = ls.decode_pointcloud_packet(pkt)
    assert pts is not None
    assert pts.shape == (2, 3)
    assert pts[0] == pytest.approx([2.0, -0.5, 0.3], abs=1e-5)
    assert pts[1] == pytest.approx([1.5, 1.0, 0.2], abs=1e-5)
    assert ls.decode_pointcloud_packet(b"\x00" * 10) is None

    # Batch decoder must match per-packet decode identically and handle empty batches.
    extracted = ls.extract_pointcloud_payload(pkt)
    assert extracted is not None and extracted[0] == ls.PCL_TYPE_CARTESIAN_HIGH
    batch_pts = ls.decode_pointcloud_batch([extracted[1], extracted[1]], [])
    assert batch_pts.shape == (4, 3)
    assert batch_pts[:2] == pytest.approx(pts, abs=1e-6)
    assert batch_pts[2:] == pytest.approx(pts, abs=1e-6)
    assert ls.decode_pointcloud_batch([], []).shape == (0, 3)
    assert ls.DEFAULT_UDP_RCVBUF_BYTES <= 262_144


def test_lidar_link_min_range_and_near_field_support_filter():
    # Mount from Q5 URDF: (0.1875, 0.1145, 0.1089).
    pts_lidar = np.array([
        # Blind-zone halo point in lidar_link (r_lidar=0.13 m < 0.15 m) that
        # transforms to base_link x=0.3075 m (outside self_filter_box front=0.30 m).
        [0.12, 0.05, 0.0],
        # Isolated near-field flying pixel (1 pt in cell at base_link x=0.35 m).
        [0.1625, 0.05, 0.05],
        # Pair of near-field strays (2 pts < 3 in cell at base_link x=0.42 m).
        [0.2325, 0.06, 0.05],
        [0.2355, 0.065, 0.06],
        # Real solid matte-black obstacle face (>=3 pts in one 3 cm cell at base_link x=0.52 m).
        [0.3325, 0.05, 0.05],
        [0.3355, 0.055, 0.06],
        [0.3385, 0.052, 0.07],
        # Single distant point (r_base > 1.0 m) must pass untouched.
        [1.8125, -0.1145, 0.30],
    ], dtype=np.float32)

    kept = ls.transform_and_filter_points(
        pts_lidar,
        ls.DEFAULT_MOUNT_XYZ_M,
        ls.DEFAULT_MOUNT_RPY_RAD,
        z_min_m=0.05,
        z_max_m=1.65,
        min_range_m=0.15,
        max_range_m=20.0,
        self_filter_box=ls.DEFAULT_SELF_FILTER_BOX,
        sector_count=720,
        near_support_min_points=3,
        near_support_cell_m=0.03,
        near_support_range_m=1.0,
    )
    # Blind-zone halo + isolated 1-pt & 2-pt near strays are dropped;
    # real obstacle face (~0.52 m) and distant point (~2.0 m) survive.
    assert kept.shape[0] >= 2
    assert kept[:, 0].min() == pytest.approx(0.52, abs=0.01)
    assert kept[:, 0].max() == pytest.approx(2.0, abs=0.01)


def test_transform_filters_floor_ceiling_self_box_and_keeps_nearest_per_sector():
    # Mount from Q5 URDF: (0.1875, 0.1145, 0.1089), rpy=(0, 0, 0).
    pts_lidar = np.array([
        [0.0, 0.0, -0.20],      # floor in base_link (z = -0.0911 < 0.05) -> dropped
        [2.0, 0.0, 2.00],       # ceiling (z = 2.1089 > 1.65) -> dropped
        [0.05, 0.05, 0.20],     # inside self_filter_box (0.2375, 0.1645) -> dropped
        [3.0, -0.1145, 0.30],   # base_link (3.1875, 0.0, 0.4089) - farther along +X
        [1.2, -0.1145, 0.50],   # base_link (1.3875, 0.0, 0.6089) - CLOSER along +X!
        [-0.1875, 1.8855, 0.40],  # base_link (0.0, 2.0, 0.5089) along +Y
    ], dtype=np.float32)

    kept = ls.transform_and_filter_points(
        pts_lidar,
        ls.DEFAULT_MOUNT_XYZ_M,
        ls.DEFAULT_MOUNT_RPY_RAD,
        z_min_m=0.05,
        z_max_m=1.65,
        min_range_m=0.15,
        max_range_m=20.0,
        self_filter_box=ls.DEFAULT_SELF_FILTER_BOX,
        sector_count=720,
    )
    assert kept.shape == (2, 3)
    # Must keep the CLOSER +X obstacle (1.3875 m), NOT the 3.1875 m point behind it.
    xs = sorted(kept[:, 0].tolist())
    assert xs[0] == pytest.approx(0.0, abs=1e-4)
    assert xs[1] == pytest.approx(1.3875, abs=1e-4)

    packed = ls.pack_pointcloud(kept)
    step, count = struct.unpack_from("<II", packed, 0)
    assert (step, count) == (12, 2)
    assert len(packed) == 8 + 2 * 12


def test_scan_interface_declaration_and_config_validation():
    client = types.SimpleNamespace(publish_laser_scan=lambda _b: True)
    plugin = ls.Plugin({}, "nvidia_desktop", None, client)

    tool = plugin.get_tool()
    assert tool["name"] == "laser_scan"
    assert tool["type"] == "sensor"
    assert tool["multiInstance"] is False
    assert [p["format"] for p in tool["topic_out"]] == ["sensor/pointcloud"]
    assert tool["topic_out"][0]["topic"] == "/nvidia_desktop/state/laser_scan/points"

    info = plugin.dispatch("info", {})
    assert info["state"] == "idle"
    assert info["integration_window_s"] == pytest.approx(ls.DEFAULT_INTEGRATION_WINDOW_S)
    assert info["near_support"] == {
        "min_points": ls.DEFAULT_NEAR_SUPPORT_MIN_POINTS,
        "cell_m": ls.DEFAULT_NEAR_SUPPORT_CELL_M,
        "range_m": ls.DEFAULT_NEAR_SUPPORT_RANGE_M,
    }
    iface = info["scan_interface"]
    assert iface["schema"] == "motus.scan/1"
    assert iface["points_topic"] == "/nvidia_desktop/state/laser_scan/points"
    assert iface["frame_id"] == "base_link"
    # Points are already transformed into base_link; residual mount is identity with urdf provenance.
    assert iface["mount_to_base"] == {"x": 0.0, "y": 0.0, "yaw": 0.0, "source": "urdf"}
    assert iface["self_filter_box"] == {"front": 0.30, "rear": 0.30, "half_width": 0.27}
    assert iface["rate_hz"] == 10.0

    # Reject non-private / non-IPv4 addresses and inverted z band.
    with pytest.raises(ValueError):
        plugin.dispatch("config", {"lidar_ip": "8.8.8.8"})
    with pytest.raises(ValueError):
        plugin.dispatch("config", {"lidar_ip": "lidar.local"})
    with pytest.raises(ValueError):
        plugin.dispatch("config", {"z_min_m": 1.5, "z_max_m": 1.0})

    updated = plugin.dispatch("config", {"lidar_ip": "192.168.8.165", "z_min_m": 0.10, "z_max_m": 1.50})
    assert updated["lidar_ip"] == "192.168.8.165"
    assert updated["z_band_m"] == [0.10, 1.50]
    assert plugin.dispatch("unknown_verb", {}) is None

    with pytest.raises(ValueError, match="integration_window_s"):
        ls.Plugin({"integration_window_s": -0.1}, "q5", None, client)
    with pytest.raises(ValueError, match="integration_window_s"):
        ls.Plugin({"integration_window_s": 1.5}, "q5", None, client)
    with pytest.raises(ValueError, match="integration_window_s"):
        ls.Plugin({"integration_window_s": True}, "q5", None, client)
    with pytest.raises(ValueError, match="near_support_min_points"):
        ls.Plugin({"near_support_min_points": 0}, "q5", None, client)
    with pytest.raises(ValueError, match="near_support_min_points"):
        ls.Plugin({"near_support_min_points": True}, "q5", None, client)
    with pytest.raises(ValueError, match="near_support_cell_m"):
        ls.Plugin({"near_support_cell_m": 0.0}, "q5", None, client)
    with pytest.raises(ValueError, match="near_support_range_m"):
        ls.Plugin({"near_support_range_m": -0.5}, "q5", None, client)


def test_sliding_integration_window_bridges_sparse_mid360_slices_and_evicts_old():
    published: list[np.ndarray] = []

    def capture(data: bytes) -> bool:
        step, count = struct.unpack_from("<II", data, 0)
        assert step == 12
        pts = np.frombuffer(data[8 : 8 + count * 12], dtype="<f4").reshape(count, 3).copy()
        published.append(pts)
        return True

    client = types.SimpleNamespace(publish_laser_scan=capture)
    plugin = ls.Plugin({"integration_window_s": 0.35}, "q5", None, client)

    # Slice 1 (t=10.0): front-left obstacle in z-band.
    p_left = np.array([[1.0, 0.5, 0.3]], dtype=np.float32)
    plugin._publish_scan_window([p_left], now_mono=10.0)
    assert published[-1].shape == (1, 3)

    # Slice 2 (t=10.1): petal sweeps high (above z_max_m -> 0 in-band points);
    # sliding window must retain Slice 1 instead of emitting an empty scan.
    p_high = np.array([[1.0, 0.0, 2.5]], dtype=np.float32)
    plugin._publish_scan_window([p_high], now_mono=10.1)
    assert published[-1].shape == (1, 3)

    # Slice 3 (t=10.2): front-right obstacle arrives -> merged scan has both sectors.
    p_right = np.array([[1.0, -0.7, 0.3]], dtype=np.float32)
    plugin._publish_scan_window([p_right], now_mono=10.2)
    assert published[-1].shape == (2, 3)

    # Slice 4 (t=10.5): Slice 1 (age 0.5s > 0.35s) is evicted; Slice 3 (age 0.3s) stays.
    plugin._publish_scan_window([p_high], now_mono=10.5)
    assert published[-1].shape == (1, 3)
    assert published[-1][0, 1] < 0.0  # front-right point survived

    # Changing z-band clears buffered slices computed under the old band.
    plugin.dispatch("config", {"z_min_m": 0.1, "z_max_m": 1.4})
    plugin._publish_scan_window([p_high], now_mono=10.55)
    assert published[-1].shape == (0, 3)


def test_loopback_mid360_handshake_streams_points_and_restores_host_cfg(monkeypatch):
    """End-to-end UDP test with a mock Livox Mid-360 on 127.0.0.1."""
    disc_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    disc_sock.bind(("127.0.0.1", 0))
    disc_port = disc_sock.getsockname()[1]

    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.bind(("127.0.0.1", 0))
    cmd_port = cmd_sock.getsockname()[1]

    monkeypatch.setattr(ls, "LIVOX_DETECTION_PORT", disc_port)

    orig_host_cfg = ls.encode_host_ip_cfg("192.168.8.100", 56301, 0)
    expected_restore_cfg = ls.encode_host_ip_cfg("192.168.8.100", 56301, ls.LIVOX_MID360_POINT_PORT)
    set_history: list[dict[int, bytes]] = []
    restored_event = threading.Event()
    stop_mock = threading.Event()

    def mock_lidar():
        disc_sock.settimeout(0.05)
        cmd_sock.settimeout(0.05)
        stream_target = None
        while not stop_mock.is_set():
            try:
                raw, addr = disc_sock.recvfrom(2048)
                frame = ls.parse_livox_cmd(raw)
                if frame and frame["cmd_id"] == ls.CMD_LIDAR_SEARCH:
                    payload = struct.pack(
                        "<BB16s4sH",
                        0,
                        9,
                        b"MOCKMID360SN0001",
                        socket.inet_aton("127.0.0.1"),
                        cmd_port,
                    )
                    ack = ls.pack_livox_cmd(
                        frame["seq"], ls.CMD_LIDAR_SEARCH, payload,
                        cmd_type=ls.CMD_TYPE_ACK, sender_type=ls.SENDER_LIDAR,
                    )
                    disc_sock.sendto(ack, addr)
            except socket.timeout:
                pass

            try:
                raw, addr = cmd_sock.recvfrom(2048)
                frame = ls.parse_livox_cmd(raw)
                if frame and frame["cmd_id"] == ls.CMD_GET_PARAM:
                    payload = struct.pack("<BHHH", 0, 1, ls.KEY_POINT_DATA_HOST_IP_CFG, 8) + orig_host_cfg
                    ack = ls.pack_livox_cmd(
                        frame["seq"], ls.CMD_GET_PARAM, payload,
                        cmd_type=ls.CMD_TYPE_ACK, sender_type=ls.SENDER_LIDAR,
                    )
                    cmd_sock.sendto(ack, addr)
                elif frame and frame["cmd_id"] == ls.CMD_SET_PARAM:
                    key_num, _ = struct.unpack_from("<HH", frame["payload"], 0)
                    off = 4
                    kvs = {}
                    for _ in range(key_num):
                        k, l = struct.unpack_from("<HH", frame["payload"], off)
                        off += 4
                        kvs[k] = frame["payload"][off : off + l]
                        off += l
                    set_history.append(kvs)
                    if ls.KEY_POINT_DATA_HOST_IP_CFG in kvs:
                        decoded = ls.decode_host_ip_cfg(kvs[ls.KEY_POINT_DATA_HOST_IP_CFG])
                        if kvs[ls.KEY_POINT_DATA_HOST_IP_CFG] == expected_restore_cfg:
                            restored_event.set()
                        elif decoded:
                            stream_target = (decoded[0], decoded[1])
                    ack = ls.pack_livox_cmd(
                        frame["seq"], ls.CMD_SET_PARAM, struct.pack("<BH", 0, 0),
                        cmd_type=ls.CMD_TYPE_ACK, sender_type=ls.SENDER_LIDAR,
                    )
                    cmd_sock.sendto(ack, addr)
            except (socket.timeout, ConnectionResetError):
                pass

            if stream_target is not None:
                pkt = _make_mid360_high_packet([
                    (2000, 0, 400, 100, 0x00),
                    (0, 1500, 500, 100, 0x00),
                ])
                cmd_sock.sendto(pkt, stream_target)
                time.sleep(0.02)

    mock_thread = threading.Thread(target=mock_lidar, daemon=True)
    mock_thread.start()

    published: list[bytes] = []
    published_event = threading.Event()

    def publish_scan(data: bytes) -> bool:
        published.append(data)
        published_event.set()
        return True

    client = types.SimpleNamespace(publish_laser_scan=publish_scan)
    plugin = ls.Plugin(
        {"lidar_ip": "127.0.0.1", "host_point_port": 0, "publish_hz": 20.0},
        "q5",
        None,
        client,
    )
    try:
        plugin.start()
        assert published_event.wait(timeout=3.0), f"no scan published: {plugin.dispatch('info', {})}"
        info = plugin.dispatch("info", {})
        assert info["lidar_connected"] is True
        assert info["lidar_sn"] == "MOCKMID360SN0001"
        assert info["scans_published"] >= 1
        assert info["last_points_count"] == 2

        step, count = struct.unpack_from("<II", published[-1], 0)
        assert (step, count) == (12, 2)

        plugin.stop()
        assert restored_event.wait(timeout=2.0), "stop() did not restore original Mid-360 host_point_ipcfg"
        assert len(set_history) >= 2
        assert set_history[-1][ls.KEY_POINT_DATA_HOST_IP_CFG] == expected_restore_cfg
    finally:
        plugin.stop()
        stop_mock.set()
        mock_thread.join(timeout=1.0)
        disc_sock.close()
        cmd_sock.close()


def test_subprocess_worker_streams_points_updates_z_band_and_restores(monkeypatch):
    """Verify the real spawn subprocess worker isolates UDP drain and restores cleanly."""
    import os

    prev_pp = os.environ.get("PYTHONPATH", "")
    pp_parts = [str(BUNDLE), str(ROOT)] + ([prev_pp] if prev_pp else [])
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join(pp_parts))
    monkeypatch.syspath_prepend(str(BUNDLE))
    import laser_scan as real_ls

    disc_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    disc_sock.bind(("127.0.0.1", 0))
    disc_port = disc_sock.getsockname()[1]

    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.bind(("127.0.0.1", 0))
    cmd_port = cmd_sock.getsockname()[1]

    monkeypatch.setattr(real_ls, "LIVOX_DETECTION_PORT", disc_port)

    orig_host_cfg = real_ls.encode_host_ip_cfg("192.168.8.100", 56301, 0)
    expected_restore_cfg = real_ls.encode_host_ip_cfg("192.168.8.100", 56301, real_ls.LIVOX_MID360_POINT_PORT)
    restored_event = threading.Event()
    stop_mock = threading.Event()

    def mock_lidar():
        disc_sock.settimeout(0.05)
        cmd_sock.settimeout(0.05)
        stream_target = None
        while not stop_mock.is_set():
            try:
                raw, addr = disc_sock.recvfrom(2048)
                frame = real_ls.parse_livox_cmd(raw)
                if frame and frame["cmd_id"] == real_ls.CMD_LIDAR_SEARCH:
                    payload = struct.pack(
                        "<BB16s4sH", 0, 9, b"MOCKSUBPROCSN001", socket.inet_aton("127.0.0.1"), cmd_port
                    )
                    disc_sock.sendto(
                        real_ls.pack_livox_cmd(
                            frame["seq"], real_ls.CMD_LIDAR_SEARCH, payload,
                            cmd_type=real_ls.CMD_TYPE_ACK, sender_type=real_ls.SENDER_LIDAR,
                        ),
                        addr,
                    )
            except (socket.timeout, ConnectionResetError):
                pass
            try:
                raw, addr = cmd_sock.recvfrom(2048)
                frame = real_ls.parse_livox_cmd(raw)
                if frame and frame["cmd_id"] == real_ls.CMD_GET_PARAM:
                    payload = struct.pack("<BHHH", 0, 1, real_ls.KEY_POINT_DATA_HOST_IP_CFG, 8) + orig_host_cfg
                    cmd_sock.sendto(
                        real_ls.pack_livox_cmd(
                            frame["seq"], real_ls.CMD_GET_PARAM, payload,
                            cmd_type=real_ls.CMD_TYPE_ACK, sender_type=real_ls.SENDER_LIDAR,
                        ),
                        addr,
                    )
                elif frame and frame["cmd_id"] == real_ls.CMD_SET_PARAM:
                    key_num, _ = struct.unpack_from("<HH", frame["payload"], 0)
                    off = 4
                    kvs = {}
                    for _ in range(key_num):
                        k, l = struct.unpack_from("<HH", frame["payload"], off)
                        off += 4
                        kvs[k] = frame["payload"][off : off + l]
                        off += l
                    if real_ls.KEY_POINT_DATA_HOST_IP_CFG in kvs:
                        if kvs[real_ls.KEY_POINT_DATA_HOST_IP_CFG] == expected_restore_cfg:
                            restored_event.set()
                        else:
                            decoded = real_ls.decode_host_ip_cfg(kvs[real_ls.KEY_POINT_DATA_HOST_IP_CFG])
                            if decoded:
                                stream_target = (decoded[0], decoded[1])
                    cmd_sock.sendto(
                        real_ls.pack_livox_cmd(
                            frame["seq"], real_ls.CMD_SET_PARAM, struct.pack("<BH", 0, 0),
                            cmd_type=real_ls.CMD_TYPE_ACK, sender_type=real_ls.SENDER_LIDAR,
                        ),
                        addr,
                    )
            except (socket.timeout, ConnectionResetError):
                pass
            if stream_target is not None:
                pkt = _make_mid360_high_packet([
                    (2000, 0, 400, 100, 0x00),
                    (0, 1500, 500, 100, 0x00),
                ])
                cmd_sock.sendto(pkt, stream_target)
                time.sleep(0.015)

    mock_thread = threading.Thread(target=mock_lidar, daemon=True)
    mock_thread.start()

    published: list[bytes] = []
    published_event = threading.Event()

    def publish_scan(data: bytes) -> bool:
        published.append(data)
        published_event.set()
        return True

    client = types.SimpleNamespace(publish_laser_scan=publish_scan)
    plugin = real_ls.Plugin(
        {"lidar_ip": "127.0.0.1", "host_point_port": 0, "publish_hz": 20.0},
        "q5",
        None,
        client,
        use_subprocess=True,
    )
    try:
        plugin.start()
        assert published_event.wait(timeout=6.0), f"no scan from subprocess: {plugin.dispatch('info', {})}"
        info = plugin.dispatch("info", {})
        assert info["worker_mode"] == "subprocess"
        assert isinstance(info["worker_pid"], int) and info["worker_pid"] > 0
        assert info["lidar_connected"] is True
        assert info["lidar_sn"] == "MOCKSUBPROCSN001"
        assert info["packets_received"] >= 1
        assert info["last_points_count"] == 2

        # Live z-band update propagates to subprocess without restart.
        updated = plugin.dispatch("config", {"z_min_m": 1.2, "z_max_m": 1.6})
        assert updated["z_band_m"] == [1.2, 1.6]
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and plugin.dispatch("info", {})["last_points_count"] != 0:
            time.sleep(0.05)
        assert plugin.dispatch("info", {})["last_points_count"] == 0

        plugin.stop()
        assert restored_event.wait(timeout=3.0), "subprocess stop() did not restore host_point_ipcfg"
    finally:
        plugin.stop()
        stop_mock.set()
        mock_thread.join(timeout=1.0)
        disc_sock.close()
        cmd_sock.close()
