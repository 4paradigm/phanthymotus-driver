"""Offline regressions against exact 0f884827 baseline; no hardware touched."""

from __future__ import annotations
import os
import sys
import threading
import time
from pathlib import Path
import pytest

WORK = Path(os.environ.get("SERVO_WORK", Path(__file__).resolve().parents[1] / "linkerhand/l20_lite"))
sys.path.insert(0, str(WORK))
import hand_imitate as vf  # noqa: E402
from pose2d_flexions import pose2d_flexions  # noqa: E402

OPEN = [254, 254, 254, 254, 254, 254, 127, 126, 127, 254]
FIST = [93, 255, 0, 0, 0, 0, 128, 128, 128, 255]
NAMES = ("thumb", "index", "middle", "ring", "pinky")


def hand_points(curled: bool) -> list:
    pts = [[0.0, 0.0, 1.0] for _ in range(21)]
    pts[0] = [0.0, 0.0, 1.0]
    for base, x in ((5, 1.0), (9, 2.0), (13, 3.0), (17, 4.0)):
        pts[base] = [x, 0.0, 1.0]
        pts[base + 1] = [x, -1.0, 1.0]
        pts[base + 2] = [x, -0.8 if curled else -2.0, 1.0]
        pts[base + 3] = [x, -0.4 if curled else -3.0, 1.0]
    pts[1], pts[2], pts[3] = [0.0, 1.0, 1.0], [0.0, 2.0, 1.0], [0.0, 2.8, 1.0]
    pts[4] = [1.0, -0.4, 1.0] if curled else [0.2, 3.4, 1.0]
    return pts


def payload(*, side="right", curled=False, timestamp=None, score=0.9, person_id=1, visible=True, extra=None):
    body = [[0.0, 0.0, 1.0] for _ in range(17)]
    left = hand_points(curled) if side == "left" and visible else [[0.0, 0.0, 0.0]] * 21
    right = hand_points(curled) if side == "right" and visible else [[0.0, 0.0, 0.0]] * 21
    person = {"id": person_id, "keypoints": body + left + right, "score": score}
    data = {
        "timestamp": time.time() if timestamp is None else timestamp,
        "count": 1,
        "image_size": [640, 480],
        "persons": [person],
    }
    if extra:
        data.update(extra)
    return data


class FakeClient:
    def __init__(self):
        self.positions = list(OPEN)
        self.writes, self.speeds, self.torques = [], [], []
        self.fail_speeds = self.fail_torques = False
        self.fail_write = False

    def get_positions(self):
        return list(self.positions)

    def set_positions(self, values):
        if self.fail_write:
            raise OSError("bus down")
        self.writes.append(list(values))
        self.positions = list(values)

    def set_speeds(self, values):
        if self.fail_speeds:
            raise OSError("bus down")
        self.speeds.append(list(values))

    def set_torques(self, values):
        if self.fail_torques:
            raise OSError("bus down")
        self.torques.append(list(values))


class FakeConnection:
    created: list = []

    def __init__(self, config):
        self.port = str(config.get("serial_port", "/dev/ttyUSB0"))
        self.side = str(config.get("side", "right"))
        self._client = FakeClient()
        self.closed = False
        FakeConnection.created.append(self)

    def get(self, side=None):
        return self._client

    def close(self):
        self.closed = True


class FakeHand:
    """Stands in for MultiHandPlugin: owns the bus lock, the serial registry
    and the peer registries the card is required to go through."""

    def __init__(self, sides=None):
        self.config = {}
        self._bus_lock = threading.RLock()
        self.command_lock = threading.RLock()
        self.sides = {"right": "/dev/ttyUSB0"} if sides is None else sides
        self.motion_peers = []
        self.stream_peers = []
        self.moving = False

    def _discover(self):
        return dict(self.sides)

    def open_connection(self, side, port):
        return FakeConnection({"side": side, "serial_port": port})

    def register_motion_peer(self, peer):
        self.motion_peers.append(peer)

    def register_stream_peer(self, peer):
        self.stream_peers.append(peer)

    def preempt_streams(self, reason):
        for peer in list(self.stream_peers):
            peer.pause_all_streams(reason)

    def is_moving(self):
        return self.moving or any(peer.is_moving() for peer in self.motion_peers)


def make_plugin(sides=None, **changes):
    cfg = {
        "right_open_pose": OPEN,
        "right_fist_pose": FIST,
        "left_open_pose": OPEN,
        "left_fist_pose": FIST,
        "speed": 100,
        "speed_ratio": 2.0,
        "torque": 100,
        "max_hz": 10,
        "max_step": 32,
        "watchdog_ms": 600,
        "max_obs_age_ms": 500,
        "thumb_from_landmarks": True,
        "angle_deadband_deg": 10,
    }
    cfg.update(changes)
    return vf.HandImitatePlugin(FakeHand(sides), cfg, None)


def _fake_open_connection(side, port):
    return FakeConnection({"side": side, "serial_port": port})


@pytest.fixture(autouse=True)
def fake_bus():
    FakeConnection.created.clear()


def start(plugin, iid="card", side=None, topic="/pose2d", seed=True):
    if side:
        plugin.dispatch("config", {"instance_id": iid, "bound_side": side})
    plugin._subscribe = lambda *_a, **_k: None
    result = plugin.dispatch("start", {"instance_id": iid, "input_topic": topic})
    assert result["state"] == "ready" and result["armed"], result
    if seed:
        plugin.accept(payload(side=plugin._streams[iid]["side"]), instance_id=iid)
    return result


def running(plugin, iid="card", side=None):
    start(plugin, iid, side)
    action = "execute" if plugin.__class__.__module__ == "hand_imitate" else "resume"
    assert plugin.dispatch(action, {"instance_id": iid, "confirm_motion": True})["state"] == "running"


def test_pose2d_visibility_channel_uses_mean_threshold():
    body = [[0.0, 0.0, 1.0] for _ in range(17)]
    points = hand_points(True)
    points[4][2] = 0.0
    visible = pose2d_flexions(body + points + points, "right")
    assert visible["index"] == 1.0
    for point in points:
        point[2] = 0.0
    assert pose2d_flexions(body + points + points, "right") == {}


def test_schema_declares_pose2d_stream_and_single_motion_gate():
    tool = make_plugin().get_tool()
    assert tool["name"] == "hand_imitate" and tool["type"] == "actuator"
    assert tool["topic_in"][0]["format"] == "sensor/pose2d"
    assert tool["inputSchema"]["x-is-dangerous"] is True
    assert tool["multiInstance"] is True
    assert tool["configSchema"]["properties"]["bound_side"]["scope"] == "instance"
    enum = tool["inputSchema"]["properties"]["action"]["enum"]
    assert {"stop", "pause", "resume", "info", "config"} <= set(enum)
    assert (
        enum[0] == "execute"
        and "x-workbench" not in tool["inputSchema"]
        and tool["inputSchema"]["properties"]["confirm_motion"]["enum"] == [True, False]
    )
    options = [a for a in enum if a not in {"start", "stop", "info", "config"}]
    titles = {o["const"]: o["title"] for o in tool["inputSchema"]["properties"]["action"]["oneOf"]}
    assert [titles[a] for a in options] == ["start", "pause", "resume"]
    assert "start" not in enum and tool["inputSchema"]["properties"]["confirm_motion"]["enum"] == [
        True,
        False,
    ]
    assert tool["inputSchema"]["x-action-params"]["resume"]["params"] == ["confirm_motion"]


@pytest.mark.parametrize(
    "change",
    [
        {"speed": 111},
        {"speed": True},
        {"speed": 0},
        {"speed_ratio": 1.2},
        {"torque": 0},
        {"torque": 256},
        {"max_hz": 0},
        {"max_hz": 21},
        {"max_step": 0},
        {"max_step": 256},
        {"watchdog_ms": 99},
        {"watchdog_ms": 5001},
        {"max_obs_age_ms": 49},
        {"max_obs_age_ms": 5001},
        {"fist_reference": 0.04},
        {"fist_reference": 1.1},
        {"flexion_gamma": 0.01},
        {"flexion_gamma": 2.1},
        {"angle_deadband_deg": 46},
        {"thumb_travel": -0.1},
        {"thumb_travel": 1.1},
        {"thumb_roll_lead": 1.1},
        {"thumb_gain": 0.9},
        {"thumb_gain": 10.1},
        {"thumb_bias": 1.1},
        {"max_hz": True},
        {"max_step": True},
        {"watchdog_ms": True},
        {"max_obs_age_ms": True},
        {"future_tolerance_ms": True},
        {"fist_reference": True},
        {"flexion_gain": True},
        {"flexion_gamma": True},
        {"angle_deadband_deg": True},
        {"thumb_gain": True},
        {"thumb_bias": True},
        {"thumb_travel": True},
        {"thumb_roll_lead": True},
        {"thumb_sway_travel": True},
        {"thumb_roll_travel": True},
        {"speed_ratio": True},
        {"thumb_root_fist": True},
        {"thumb_adaptive": "false"},
        {"thumb_adaptive": 0},
        {"thumb_from_landmarks": "false"},
        {"thumb_from_landmarks": 1},
        {"thumb_adaptive": None},
    ],
)
def test_invalid_configuration_is_refused(change):
    with pytest.raises(ValueError):
        make_plugin(**change)


@pytest.mark.parametrize(
    "change",
    [
        {"left_open_pose": None},
        {"right_fist_pose": None},
        {"right_open_pose": [0] * 9},
        {"right_fist_pose": [0] * 9},
        {"right_open_pose": [256] + [0] * 9},
    ],
)
def test_bad_or_partial_calibration_is_refused(change):
    with pytest.raises(ValueError):
        make_plugin(**change)


def test_configuration_needs_at_least_one_calibrated_side():
    with pytest.raises(ValueError, match="left_open_pose"):
        vf.HandImitatePlugin(FakeHand(), {}, None)


def test_start_requires_topic_and_side_detection_is_strict():
    plugin = make_plugin()
    assert plugin.dispatch("start", {"instance_id": "card"})["state"] == "error"
    plugin = make_plugin(sides={"left": "l", "right": "r"})
    plugin._subscribe = lambda *_a, **_k: None
    with pytest.raises(RuntimeError, match="0 只或多只手"):
        plugin.dispatch("start", {"instance_id": "card", "input_topic": "/p"})


def test_start_arms_without_torque_and_resume_needs_confirmation():
    plugin = make_plugin()
    start(plugin)
    assert plugin._streams["card"]["paused"] is True
    assert FakeConnection.created[-1]._client.torques == []
    assert plugin.accept(payload()) is False
    assert plugin.dispatch("resume", {"instance_id": "card"})["state"] == "error"
    assert plugin.dispatch("resume", {"instance_id": "card", "confirm_motion": True})["state"] == "error"
    assert plugin.dispatch("execute", {"instance_id": "card"})["state"] == "error"
    assert plugin.dispatch("execute", {"instance_id": "card", "confirm_motion": True})["state"] == "running"


def test_resume_energizes_speed_and_torque_with_thumb_gear_scale():
    plugin = make_plugin()
    running(plugin)
    client = FakeConnection.created[-1]._client
    assert client.speeds[-1] == [92, 92, 200, 200, 200, 200, 200, 200, 200, 114]
    assert client.torques[-1] == [100] * 10


def test_pause_and_stop_release_torque_and_clear_state():
    plugin = make_plugin()
    running(plugin)
    connection = FakeConnection.created[-1]
    assert plugin.dispatch("pause", {"instance_id": "card"})["state"] == "paused"
    assert connection._client.torques[-1] == [0] * 10
    assert plugin.accept(payload()) is False
    assert plugin.dispatch("stop", {})["torque_released"] is True
    assert connection.closed and plugin._streams == {}


def test_card_registers_as_a_stream_peer_and_shares_the_hand_serial_registry():
    plugin = make_plugin()
    assert plugin.hand.stream_peers == [plugin]
    assert plugin.hand.motion_peers == []
    assert plugin._command_lock is plugin.hand.command_lock
    start(plugin)
    # The connection must come from the hand, which is what keeps one serial
    # descriptor per physical port refcounted across every card on the bus.
    assert plugin._connections["card"] in FakeConnection.created
    plugin.dispatch("stop", {})
    assert plugin._streams == {}


def test_config_binding_and_exclusive_ownership():
    plugin = make_plugin(sides={"left": "l", "right": "r"})
    result = plugin.dispatch("config", {"instance_id": "a", "bound_side": "left"})
    assert result == {"state": "configured", "instance_id": "a", "bound_side": "left"}
    start(plugin, "a", side="left")
    with pytest.raises(ValueError, match="already bound"):
        plugin.dispatch("config", {"instance_id": "b", "bound_side": "left"})
    assert plugin.dispatch("config", {"instance_id": "b", "bound_side": "right"})["state"] == "configured"
    with pytest.raises(RuntimeError, match="cannot change binding"):
        plugin.dispatch("config", {"instance_id": "a", "bound_side": "right"})
    with pytest.raises(ValueError, match="required"):
        plugin.dispatch("config", {"bound_side": "left"})


def test_start_is_idempotent_and_info_reports_state():
    plugin = make_plugin()
    start(plugin)
    again = plugin.dispatch("start", {"instance_id": "card", "input_topic": "/pose2d"})
    assert again["state"] == "ready" and again["armed"] and "already started" in again["message"]
    info = plugin.dispatch("info", {"instance_id": "card"})
    assert info["state"] == "armed" and info["bound_side"] is None
    assert info["detected_sides"] == ["right"]
    assert info["topic"] == ""
    assert info["topic_in"] == []
    assert info["calibrated_sides"] == ["left", "right"]


def test_subscription_failure_cleans_up():
    plugin = make_plugin()

    def boom(*_a, **_k):
        raise RuntimeError("no ros")

    plugin._subscribe = boom
    result = plugin.dispatch("start", {"instance_id": "card", "input_topic": "/p"})
    assert result["state"] == "error" and "subscribe failed" in result["error"]
    assert plugin._streams == {} and FakeConnection.created[-1].closed


def test_connection_is_rebuilt_when_side_or_port_changes():
    plugin = make_plugin()
    first = plugin._connection("card", "right", "/dev/a")
    assert plugin._connection("card", "right", "/dev/a") is first
    second = plugin._connection("card", "left", "/dev/b")
    assert second is not first and first.closed is True


def test_first_pose2d_sample_writes_a_clamped_ten_joint_command():
    plugin = make_plugin()
    running(plugin)
    assert plugin.accept(payload(curled=True)) is True, plugin._rejects[-3:]
    client = FakeConnection.created[-1]._client
    assert len(client.writes) == 1 and len(client.writes[0]) == 10
    assert client.writes[0][2] == OPEN[2] - plugin.max_step
    assert plugin._streams["card"]["commands"] == 1
    assert plugin._streams["card"]["target"][2] == FIST[2]


def test_non_pose2d_missing_and_stale_timestamps_are_rejected():
    plugin = make_plugin()
    running(plugin)
    client = FakeConnection.created[-1]._client
    for data in (
        {"persons": []},
        payload(extra={"timestamp": None}),
        payload(timestamp=True),
        payload(timestamp=float("inf")),
        payload(timestamp=0),
    ):
        assert plugin.accept(data) is False
    assert client.writes == []
    assert plugin.accept(payload(timestamp=time.time() - 2.0)) is False
    assert client.writes == []


def test_bound_side_must_be_visible_and_drives_only_its_slice():
    plugin = make_plugin()
    running(plugin, side="right")
    assert plugin.accept(payload(side="left", curled=True)) is False
    assert FakeConnection.created[-1]._client.writes == []
    assert plugin.accept(payload(side="right", curled=True)) is True


def test_person_lock_ignores_a_higher_scoring_bystander():
    plugin = make_plugin()
    first = payload(person_id=1, score=0.9)
    second = payload(person_id=2, score=0.8)
    chosen = plugin._select_person("card", first["persons"] + second["persons"])
    assert chosen["id"] == 1
    swapped = payload(person_id=1, score=0.1)["persons"] + payload(person_id=2, score=0.9)["persons"]
    assert plugin._select_person("card", swapped)["id"] == 1


def test_throttle_rejects_a_second_frame_inside_one_period():
    plugin = make_plugin()
    plugin.deadband = 0.0  # isolate throttle: sink slew steps are small by design
    running(plugin)
    assert plugin.accept(payload(curled=True)) is True
    assert plugin.accept(payload(curled=True)) is False
    assert plugin._rejects[-1] == "throttled"
    plugin._streams["card"]["last_command_monotonic"] = 0.0
    assert plugin.accept(payload(curled=False)) is True


def test_per_finger_deadband_holds_small_jitter():
    plugin = make_plugin()
    running(plugin)
    stream = plugin._streams["card"]
    values = (0.3,) * 5
    stream["accepted_flexions"] = dict.fromkeys(NAMES, 0.5)
    assert (
        plugin._apply_flexions("card", stream, {}, values, time.monotonic(), int(time.time() * 1000)) is False
    )
    assert plugin._rejects[-1] == "deadband"
    stream["accepted_flexions"]["index"] = 0.4
    assert (
        plugin._apply_flexions("card", stream, {}, values, time.monotonic(), int(time.time() * 1000)) is True
    )


def test_watchdog_releases_torque_then_fresh_data_reenergizes():
    plugin = make_plugin()
    running(plugin)
    assert plugin.accept(payload(curled=True)) is True
    client = FakeConnection.created[-1]._client
    stream = plugin._streams["card"]
    stream["sink"]._last_apply_ms = int(time.monotonic() * 1000) - 5000
    stream["sink"]._last_watchdog_ms = None
    plugin._on_watchdog()
    assert stream["starved"] is True
    assert client.torques[-1] == [0] * 10
    assert "600" in plugin._last_error
    stream["last_command_monotonic"] = 0.0
    assert plugin.accept(payload(curled=False)) is True
    assert stream["starved"] is False
    assert client.torques[-1] == [100] * 10


def test_write_failure_releases_and_stops_every_stream():
    plugin = make_plugin()
    running(plugin)
    FakeConnection.created[-1]._client.fail_write = True
    assert plugin.accept(payload(curled=True)) is False
    assert plugin._streams == {}
    assert FakeConnection.created[-1]._client.torques[-1] == [0] * 10
    assert "write failed" in plugin._rejects[-1]


def test_two_instances_do_not_drive_each_others_hand():
    plugin = make_plugin(sides={"left": "l", "right": "r"})
    start(plugin, "a", side="left")
    start(plugin, "b", side="right")
    plugin.dispatch("execute", {"instance_id": "a", "confirm_motion": True})
    plugin.dispatch("execute", {"instance_id": "b", "confirm_motion": True})
    left, right = FakeConnection.created[0]._client, FakeConnection.created[1]._client
    assert plugin.accept(payload(side="right", curled=True), instance_id="b") is True
    assert len(right.writes) == 1 and left.writes == []
    assert plugin.accept(payload(side="left", curled=True), instance_id="a") is True
    assert len(left.writes) == 1 and len(right.writes) == 1


def test_accept_without_instance_id_refuses_ambiguity():
    plugin = make_plugin(sides={"left": "l", "right": "r"})
    start(plugin, "a", side="left")
    start(plugin, "b", side="right")
    plugin.dispatch("execute", {"instance_id": "a", "confirm_motion": True})
    plugin.dispatch("execute", {"instance_id": "b", "confirm_motion": True})
    assert plugin.accept(payload()) is False
    assert plugin._rejects[-1] == "multiple streams: instance_id is required"


def test_active_hand_connection_listing_and_watchdog_abort():
    plugin = make_plugin()
    running(plugin)
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    assert plugin.accept(payload(curled=True))
    sink = stream["sink"]
    sink._last_apply_ms = int(time.monotonic() * 1000) - 5000
    sink._last_watchdog_ms = None
    sink._watchdog_strikes = 4
    plugin._on_watchdog()
    # Fifth period escalates to stood_down, not teardown: sink/subscription survive.
    assert plugin._streams["card"] is stream and stream["starved"] and client.torques[-1] == [0] * 10
    assert sink.stats()["stood_down"] is True
    stream["last_command_monotonic"] = 0
    assert (
        plugin.accept(payload(curled=True)) and client.torques[-1] == [100] * 10 and stream["commands"] == 2
    )
    assert len(FakeConnection.created) == 1


def original_modules():
    import subprocess, types, pose2d_flexions as geometry

    result = subprocess.run(
        ["git", "show", "0f884827:linkerhand/l20_lite/hand_imitate.py"],
        cwd=WORK,
        capture_output=True,
        text=True,
    )
    if result.returncode:
        pytest.skip("historical mapping commit unavailable in shallow checkout")
    original = types.ModuleType("original_hand_imitate")
    exec(compile(result.stdout, "0f884827/hand_imitate.py", "exec"), original.__dict__)
    return original, geometry


def test_seeded_mapping_matches_original_exactly():
    import random

    original, geometry = original_modules()
    rng = random.Random(572)
    for speed in range(1, 256):
        assert vf.joint_speeds(speed) == original.joint_speeds(speed)
    for _ in range(1000):
        curls = {name: rng.random() for name in NAMES}
        opts = dict(
            gamma=rng.uniform(0.05, 2),
            thumb_travel=rng.random(),
            thumb_sway_travel=rng.random(),
            thumb_roll_travel=rng.random(),
            thumb_roll_lead=rng.random(),
            thumb_root_fist=rng.randrange(256),
            thumb_override=rng.choice([None, rng.random()]),
        )
        assert vf.target_from_flexions(curls, OPEN, FIST, **opts) == original.target_from_flexions(
            curls, OPEN, FIST, **opts
        )
        points = [[rng.uniform(-4, 4), rng.uniform(-4, 4), rng.random()] for _ in range(59)]
        for side in ("left", "right"):
            assert pose2d_flexions(points, side) == geometry.pose2d_flexions(points, side)
        assert vf.thumb_opposition_from_landmarks(points[:21]) == original.thumb_opposition_from_landmarks(
            points[:21]
        )
        value, lo, hi = rng.random(), rng.random(), rng.random()
        assert vf.adaptive_weight(value, lo, hi) == original.adaptive_weight(value, lo, hi)
        reference = rng.uniform(0.05, 1)
        assert vf.normalized_grasp(curls, reference) == original.normalized_grasp(curls, reference, 0)
        current = [rng.randrange(256) for _ in range(10)]
        target = list(reversed(current))
        step = rng.randrange(1, 256)
        assert vf.clamp_step(current, target, step) == original.clamp_step(current, target, step)


def test_latest_jitter_descriptor_and_ttl_regressions(monkeypatch):
    lo = hi = None
    for value in (0.50, 0.52, 0.49, 0.53, 0.48):
        weight, lo, hi = vf.adaptive_weight(value, lo, hi)
        assert weight is None
    assert vf.adaptive_weight(0.8, 0.3, 0.3) == (1.0, 0.3, 0.8)
    plugin = make_plugin(angle_deadband_deg=0, watchdog_ms=1000)
    running(plugin)
    stream = plugin._streams["card"]
    stream["thumb_override"] = 0.37
    monkeypatch.setattr(vf, "thumb_opposition_from_landmarks", lambda _: 0.5)
    stream["hand_landmarks"] = hand_points(False)
    assert plugin._apply_flexions("card", stream, {}, (0.3,) * 5, time.monotonic(), 1)
    assert stream["thumb_override"] == 0.37
    assert stream["target"] == vf.target_from_flexions(
        dict.fromkeys(NAMES, 0.5), OPEN, FIST, thumb_override=0.37, thumb_travel=0.6
    )
    info = plugin.dispatch("info", {})
    assert info["control_interface"] == plugin._descriptor
    info["control_interface"]["mode"] = "changed"
    assert plugin.dispatch("info", {})["control_interface"]["mode"] == "joint_position"
    captured = []
    submit = stream["sink"].submit
    monkeypatch.setattr(
        stream["sink"], "submit", lambda message: (captured.append(dict(message)), submit(message))[1]
    )
    stream["last_command_monotonic"] = 0
    plugin.accept(payload(curled=True))
    assert captured[-1]["ttl_ms"] == 500 < plugin.watchdog_ms
    plugin.max_obs_age_ms = 100
    stream["last_command_monotonic"] = 0
    plugin.accept(payload())
    assert captured[-1]["ttl_ms"] == 200


def test_pause_resume_and_replayed_binding_keep_stream_identity():
    plugin = make_plugin()
    running(plugin, side="right")
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    assert plugin.dispatch("config", {"instance_id": "card", "bound_side": "right"})["state"] == "configured"
    assert plugin._streams["card"] is stream and not stream["paused"]
    assert plugin.dispatch("pause", {})["state"] == "paused" and client.torques[-1] == [0] * 10
    assert plugin.dispatch("info", {})["state"] == "paused"
    assert plugin.dispatch("resume", {"confirm_motion": False})["state"] == "error" and stream["paused"]
    assert plugin.dispatch("resume", {"confirm_motion": True})["state"] == "running"
    count = len(client.torques)
    plugin.dispatch("execute", {"confirm_motion": True})
    assert len(client.torques) == count


def test_real_hand_shares_one_serial_registry_with_the_imitate_card():
    import modbus_device as md
    from common.vendor_runtime import load_config

    config = load_config(str(WORK / "main.py"))
    hand = md.MultiHandPlugin(config, config["plugins"]["hand"])
    connection = hand.open_connection("right", "/dev/fake")
    # Same registry and same lock as the hand card: one descriptor per port,
    # refcounted, so discovery can reach an open port without reopening it.
    assert connection._ports is hand._serial_ports
    assert connection._lock is hand._serial_port_lock


def test_stream_and_gesture_handover():
    class FakeGesture:
        def __init__(self):
            self.moving = False

        def is_moving(self):
            return self.moving

    plugin = make_plugin()
    gesture = FakeGesture()
    # Both cards register with the hand; neither reaches into the other.
    plugin.hand.register_motion_peer(gesture)
    start(plugin)
    gesture.moving = True
    r = plugin.dispatch("execute", {"instance_id": "card", "confirm_motion": True})
    assert r["state"] == "error", r
    gesture.moving = False
    assert plugin.dispatch("execute", {"instance_id": "card", "confirm_motion": True})["state"] == "running"
    assert not plugin._streams["card"]["paused"]
    assert plugin.is_moving() is True
    # A stream is pre-empted by the hand, not by the gesture card calling it.
    plugin.hand.preempt_streams("hand_gesture.ok")
    assert plugin._streams["card"]["paused"] is True and plugin.is_moving() is False


@pytest.mark.parametrize("gamma,gain,reference", [(1.0, 1.0, 0.6), (0.3, 2.0, 0.2)])
def test_throttled_frames_do_not_advance_sink_and_raw_steps_stay_bounded(monkeypatch, gamma, gain, reference):
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    plugin = make_plugin(
        angle_deadband_deg=0, flexion_gamma=gamma, flexion_gain=gain, fist_reference=reference
    )
    running(plugin)
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    assert plugin.accept(payload())
    baseline = (stream["sink"]._last_values, stream["sink"]._last_apply_ms, stream["sink_seq"])
    for value in (0.2, 0.4, 0.8):
        clock[0] += 0.01
        monkeypatch.setattr(vf, "pose2d_flexions", lambda *a, v=value, **k: dict.fromkeys(NAMES, v))
        assert not plugin.accept(payload())
        assert (stream["sink"]._last_values, stream["sink"]._last_apply_ms, stream["sink_seq"]) == baseline
    for _ in range(12):
        clock[0] += 0.11
        before = list(client.positions)
        assert plugin.accept(payload())
        assert max(abs(a - b) for a, b in zip(client.writes[-1], before)) <= plugin.max_step
    assert client.positions[2:6] == FIST[2:6]


@pytest.mark.parametrize("bound", [False, True])
def test_primary_hand_preempts_servo_and_blocks_restart_until_completion(monkeypatch, bound):
    import modbus_device as md
    from common.vendor_runtime import load_config

    config = load_config(str(WORK / "main.py"))
    hand = md.MultiHandPlugin(config, config["plugins"]["hand"])
    plugin = vf.HandImitatePlugin(hand, config["plugins"]["hand_imitate"])
    monkeypatch.setattr(hand, "_discover", lambda: {"right": "/dev/fake"})
    monkeypatch.setattr(hand, "open_connection", _fake_open_connection)
    running(plugin)
    client = plugin._connections["card"]._client

    def move(action, args):
        assert plugin._streams["card"]["paused"] and client.torques[-1] == [0] * 10
        hand._legacy._active = {"action": action}
        return {"state": "running"}

    controller = hand._legacy
    if bound:
        hand._bindings["manual"] = "right"
        hand._controllers["manual"] = controller
        monkeypatch.setattr(hand, "_controller", lambda *args: controller)
    monkeypatch.setattr(controller, "dispatch", move)
    with pytest.raises(ValueError):
        hand.dispatch("set_positions", {"index_flex": 100})
    assert plugin.is_moving()
    assert (
        hand.dispatch("set_positions", {"instance_id": "manual", "index_flex": 100, "confirm_motion": True})[
            "state"
        ]
        == "running"
    )
    assert plugin.dispatch("resume", {"confirm_motion": True})["state"] == "error"
    assert not plugin.accept(payload(curled=True))
    hand._legacy._active = None
    assert plugin.dispatch("resume", {"confirm_motion": True})["state"] == "running"


def test_real_gesture_preempts_and_excludes_primary_hand(monkeypatch):
    import modbus_device as md
    from common.vendor_runtime import load_config

    cfg = load_config(str(WORK / "main.py"))
    plugins = md.build_plugins(cfg, "", None)
    hand, gesture, plugin = [
        next(p for p in plugins if p.PREFIX == name) for name in ("hand", "hand_gesture", "hand_imitate")
    ]
    monkeypatch.setattr(hand, "_discover", lambda: {"right": "/dev/fake"})
    monkeypatch.setattr(hand, "open_connection", _fake_open_connection)
    running(plugin)
    monkeypatch.setattr(gesture, "_prepare", lambda *args: {})
    monkeypatch.setattr(threading.Thread, "start", lambda self: None)
    assert gesture.dispatch("ok_gesture", {"confirm_motion": True})["state"] == "running"
    assert (
        plugin._streams["card"]["paused"]
        and plugin.dispatch("resume", {"confirm_motion": True})["state"] == "error"
    )
    with pytest.raises(RuntimeError):
        hand.dispatch("open", {"confirm_motion": True})
    gesture._active = None
    assert plugin.dispatch("resume", {"confirm_motion": True})["state"] == "running"


def test_pause_waits_for_inflight_frame_before_releasing_torque(monkeypatch):
    plugin = make_plugin()
    running(plugin)
    client = plugin._connections["card"]._client
    entered, finish, paused = threading.Event(), threading.Event(), threading.Event()
    write = client.set_positions

    def blocked(values):
        entered.set()
        assert finish.wait(2)
        write(values)

    monkeypatch.setattr(client, "set_positions", blocked)
    frame = threading.Thread(target=lambda: plugin.accept(payload(curled=True)))
    frame.start()
    assert entered.wait(2)
    pause = threading.Thread(target=lambda: (plugin.pause_all_streams("hand.open"), paused.set()))
    pause.start()
    assert not paused.wait(0.05)
    finish.set()
    frame.join(2)
    pause.join(2)
    assert paused.is_set() and client.torques[-1] == [0] * 10
    count = len(client.writes)
    assert not plugin.accept(payload(curled=True))
    assert len(client.writes) == count


def test_failed_position_read_releases_instead_of_writing_unbounded_target(monkeypatch):
    plugin = make_plugin()
    running(plugin)
    client = plugin._connections["card"]._client
    monkeypatch.setattr(client, "get_positions", lambda: [0] * 9)
    assert not plugin.accept(payload(curled=True))
    assert not client.writes and client.torques[-1] == [0] * 10 and not plugin._streams


def test_deployed_watchdog_is_bounded_and_observation_age_is_measured():
    import yaml

    cfg = yaml.safe_load((WORK / "config.yaml").read_text())["plugins"]["hand_imitate"]
    assert cfg["watchdog_ms"] == 1000 and cfg["max_obs_age_ms"] == 500 < cfg["watchdog_ms"]
    plugin = make_plugin(watchdog_ms=cfg["watchdog_ms"], max_obs_age_ms=cfg["max_obs_age_ms"])
    assert plugin._descriptor["rate"]["watchdog_ms"] == 1000
    running(plugin)
    assert plugin.accept(payload(curled=True, timestamp=time.time() - 0.3))
    stats = plugin.dispatch("info", {})["obs_age_ms"]
    assert stats["samples"] == 1 and 250 <= stats["last"] <= 700
    assert stats["max"] == stats["p99"] == stats["last"]


def test_future_timestamp_is_rejected_and_negative_age_is_not_clamped():
    plugin = make_plugin()
    running(plugin)
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    assert not plugin.accept(payload(timestamp=time.time() + 5))
    assert "future timestamp" in plugin._rejects[-1] and client.writes == []
    assert stream["sink_seq"] == 0 and not stream.get("obs_ages_ms")
    assert plugin.accept(payload(curled=True, timestamp=time.time() + 0.02))
    stats = plugin.dispatch("info", {})["obs_age_ms"]
    assert stats["samples"] == 1 and stats["last"] < 0


@pytest.mark.parametrize("stamp", [None, True, "now", 0, float("nan"), float("inf")])
def test_required_capture_timestamp_is_validated_before_energizing(stamp):
    plugin = make_plugin()
    start(plugin, seed=False)
    client = plugin._connections["card"]._client
    assert plugin.dispatch("execute", {"confirm_motion": True})["state"] == "error"
    data = payload()
    data.pop("timestamp")
    if stamp is not None:
        data["timestamp"] = stamp
    assert not plugin.accept(data)
    result = plugin.dispatch("execute", {"confirm_motion": True})
    assert result["state"] == "error" and "timestamp" in result["error"]
    assert result["input_contract"]["required"] == ["persons", "timestamp"]
    assert not client.torques and not client.speeds and not client.writes
    assert plugin.dispatch("info", {})["input_error"]
    # Still refused: no valid sample has arrived yet.
    assert plugin.dispatch("execute", {"confirm_motion": True})["state"] == "error"
    # A compliant paused sample validates input without energizing...
    assert not plugin.accept(payload()) and not client.torques
    # ...only then may a confirmed execute energize.
    assert plugin.dispatch("execute", {"confirm_motion": True})["state"] == "running"


def test_expired_preflight_and_paused_samples_never_enable_motion():
    plugin = make_plugin()
    start(plugin)
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    stream["input_stamp_ms"] -= 1000
    assert plugin.dispatch("execute", {"confirm_motion": True})["state"] == "error" and not client.torques
    assert not plugin.accept(payload()) and stream["sink_seq"] == 0
    assert plugin.dispatch("execute", {"confirm_motion": True})["state"] == "running"
    plugin.dispatch("pause", {})
    count = len(client.torques)
    assert not plugin.accept(payload(curled=True)) and len(client.torques) == count
    assert plugin.dispatch("resume", {"confirm_motion": True})["state"] == "running"


def test_deployed_speed_vector_is_unchanged_and_contract_is_declared():
    import yaml

    cfg = yaml.safe_load((WORK / "config.yaml").read_text())["plugins"]["hand_imitate"]
    plugin = make_plugin(**cfg)
    running(plugin)
    assert plugin._connections["card"]._client.speeds[-1] == [
        118,
        117,
        255,
        255,
        255,
        255,
        255,
        255,
        255,
        146,
    ]
    declared = plugin.get_tool()["topic_in"][0]["contract"]
    assert declared["id"] == "motus.pose2d.timestamped/1" and declared["required"] == ["persons", "timestamp"]
    assert "not energizing" in declared["hands"] and "no position command" in declared["visibility"]


def test_invisible_bound_hand_still_energizes_but_writes_nothing():
    plugin = make_plugin()
    start(plugin, seed=False)
    client = plugin._connections["card"]._client
    assert not plugin.accept(payload(visible=False, timestamp=time.time()))
    info = plugin.dispatch("info", {})
    assert info["input_error"] == "" and "not visible" in info["hand_error"]
    result = plugin.dispatch("execute", {"confirm_motion": True})
    assert result["state"] == "running" and result["energized"] is True and client.torques[-1] == [100] * 10
    assert not client.writes
    assert plugin.accept(payload(curled=True)) and client.writes
    assert plugin.dispatch("info", {})["energized"] is True


def test_hands_disabled_payload_is_a_contract_error_not_a_silent_start():
    plugin = make_plugin()
    start(plugin, seed=False)
    data = payload()
    data["persons"][0]["keypoints"] = data["persons"][0]["keypoints"][:17]
    assert not plugin.accept(data)
    assert "hands not enabled" in plugin.dispatch("info", {})["input_error"]
    result = plugin.dispatch("execute", {"confirm_motion": True})
    assert result["state"] == "error" and "hands not enabled" in result["error"]


@pytest.mark.parametrize("field", ["fail_speeds", "fail_torques"])
def test_deferred_energize_failure_releases_and_stops_instead_of_raising(field):
    plugin = make_plugin()
    running(plugin)
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    assert plugin.accept(payload(curled=True))
    sink = stream["sink"]
    sink._last_apply_ms = int(time.monotonic() * 1000) - 5000
    sink._last_watchdog_ms = None
    sink._watchdog_strikes = 4
    plugin._on_watchdog()
    assert stream["starved"] and not stream["energized"] and plugin._streams
    setattr(client, field, True)
    stream["last_command_monotonic"] = 0
    assert not plugin.accept(payload(curled=True))  # must not propagate out of the callback
    assert plugin._streams == {} and "energize failed" in plugin._rejects[-1]
    assert client.torques[-1] == [0] * 10


def test_immediate_energize_without_any_frame_releases_torque():
    plugin = make_plugin()
    start(plugin, seed=False)
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    assert not plugin.accept(payload(visible=False)) and stream["input_stamp_ms"]
    assert (
        plugin.dispatch("execute", {"confirm_motion": True})["energized"] is True
        and client.torques[-1] == [100] * 10
    )
    stream["last_data_monotonic"] -= 5
    plugin._on_watchdog()
    assert client.torques[-1] == [0] * 10 and stream["starved"] and not stream["energized"]


def test_occluded_locked_person_yields_to_a_visible_hand_after_grace():
    plugin = make_plugin()
    locked = payload(person_id=1, score=0.9)["persons"][0]
    assert plugin._select_person("card", [locked], "right")["id"] == 1
    hidden = payload(person_id=1, score=0.9, visible=False)["persons"][0]
    other = payload(person_id=2, score=0.8)["persons"][0]
    assert plugin._select_person("card", [hidden, other], "right")["id"] == 1  # brief occlusion: keep lock
    plugin._person_seen["card"] -= 0.6
    assert (
        plugin._select_person("card", [hidden, other], "right")["id"] == 2
    )  # grace expired: follow visible hand
    assert plugin._select_person("card", [hidden, other], "right")["id"] == 2


@pytest.mark.parametrize("bad", [None, 5, True, "ab", {}, [0.0]])
def test_malformed_hand_keypoints_are_rejected_without_raising(bad):
    plugin = make_plugin()
    running(plugin)
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    data = payload()
    data["persons"][0]["keypoints"][38] = bad
    assert not plugin.accept(data)  # no exception escapes the callback
    assert plugin._streams and plugin._last_error == ""  # streams and torque path intact
    assert stream["input_error"] or stream["hand_error"]
    stream["last_command_monotonic"] = 0
    assert plugin.accept(payload(curled=True)) and client.writes


def test_invisible_bound_hand_with_malformed_other_slice_is_rejected_safely():
    plugin = make_plugin()
    running(plugin)
    stream = plugin._streams["card"]
    client = plugin._connections["card"]._client
    data = payload(visible=False)
    data["persons"][0]["keypoints"][17] = 5  # left slice malformed
    assert not plugin.accept(data)  # diagnostic parse must not raise
    assert plugin._streams and stream["hand_error"] and client.torques
    stream["last_command_monotonic"] = 0
    assert plugin.accept(payload(curled=True)) and client.writes
